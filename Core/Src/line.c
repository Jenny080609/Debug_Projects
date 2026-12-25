#include "line.h"
#include "motor.h"

/* 从车头左侧到右侧依次是 PB0、PB1、PB5、PB3、PB4。 */
static const uint16_t pins[LINE_SENSOR_NUM] = {
    GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_5, GPIO_PIN_3, GPIO_PIN_4
};

void Line_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    int i;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();   /* 释放 PB3、PB4，保留 SWD */

    for (i = 0; i < LINE_SENSOR_NUM; i++)
        gpio.Pin |= pins[i];
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);
}

const char *Line_ReadSensors(void)
{
    static char sensors[LINE_SENSOR_NUM + 1];
    uint32_t input = GPIOB->IDR;     /* 一次读出五路，避免先后采样 */
    int i;

    for (i = 0; i < LINE_SENSOR_NUM; i++)
        sensors[i] = (input & pins[i]) ? '1' : '0';
    return sensors;
}

uint8_t Line_TickIsr(void)
{
    static int ticks;
    if (++ticks < LC_TICK_MS) return 0;
    ticks = 0;
    return 1;
}

/* 中断写入，主循环读取。 */
volatile int16_t g_line_snap_e, g_line_snap_steer;
volatile uint8_t g_line_snap_cnt, g_line_snap_state;
volatile uint8_t g_line_black_evt;
volatile uint32_t g_line_black_ms;

#if LC_TRACE_ENABLE
volatile uint32_t g_trace_total;
volatile int8_t g_line_snap_p, g_line_snap_d;
volatile int16_t g_line_snap_v;
#endif

static int base_speed, drive_speed, odo_speed;
static int exit_ticks;
static int turn_recover_ticks;
static uint32_t start_ms, distance_x100;
static int last_error, last_turn, last_count, direction;
static int bend_ticks, bend_kind, edge_brake, soft_edge, center_ticks;
static int change_x16, pd_ready, straight_ticks;

static int black_ticks, have_marker;
static uint32_t black_start_ms, marker_mm;
typedef enum { RING_NONE, RING_ENTER, RING_INSIDE, RING_EXIT } RingState;
static RingState ring_state;
static int fork_ticks, opposite_ticks;
/* Pass the return leg, reacquire the main line, then take the next fork. */
enum { SEEK_RETURN, CHECK_RETURN, PASS_RETURN, SEEK_ENTRY };
static int fork_phase, main_ticks, return_seen, edge_run, required_hits;
enum { TRACK_LINE, HOLD_MAIN, SOFT_MAIN };
#define RETURN_CONFIRM_TICKS 3
#define RETURN_STRONG_TICKS 5
#define RETURN_EDGE_TICKS 5
#define RETURN_EDGE_LIMIT 8
static uint32_t return_ms, return_mm;
#define RETURN_PROBE_MS 80U
#define RETURN_CLEAR_MM 35U
#define ENTRY_WINDOW_MM 900U
/* Confirmation includes active steering and normal tracking. */
#define RING_CONFIRM_MS 650U
#define RING_CENTER_TICKS 3
#define RING_EXIT_CENTER_TICKS 5
#define RING_EXIT_WHITE_TICKS  8U   /* 捕获目标线后最多容忍8拍全白，不计入回中 */
static uint32_t fork_mm, guide_start, last_attempt_mm;
#define RING_REARM_MM 300U
static int guiding, guide_seen, guide_center;
/* Single-sample latch, consumed by the ISR after Line_ControlStep. */
enum { ENTER_REJECT = 13, EXIT_REJECT = 14, EXIT_ACCEPT = 15 };
static uint8_t ring_event;
/* 3 samples including the original neutral sample, once per entry. */
#define ENTRY_COAST_MS (3U * LC_TICK_MS)
static uint32_t coast_start;
static uint8_t coast_used, coast_active;
/* 出环独立确认：目标线锁存、连续中心计数、捕获后的短暂全白计数。 */
static uint8_t exit_target, exit_center_run, exit_white_run;

enum { HOLD, GAP, CORNER, EDGE, PIVOT };
static int action, white_ticks, pivot_active;
static int brake_pending, brake_active;
static uint32_t brake_start_ms;
static uint32_t action_ms, action_mm, pivot_ms, stop_white_ms;

static int samples, error_squared, swings, last_sign, saturated;
static int straight_sum, straight_count;

#if LC_TRACE_ENABLE
uint8_t Line_TraceMode(void)
{
    if (ring_event) return ring_event;
    if (fork_phase == CHECK_RETURN) return 12;
    if (fork_phase == PASS_RETURN) return 10;
    if (fork_phase == SEEK_ENTRY) return 11;
    if (ring_state == RING_ENTER) return guiding ? 5 : 8;
    if (ring_state == RING_EXIT) return guiding ? 7 : 9;
    if (white_ticks) return (uint8_t)action;
    if (ring_state == RING_INSIDE && !bend_ticks) return 6;
    return bend_ticks ? (uint8_t)bend_kind : HOLD;
}
#endif

static int Abs(int x)
{
    return x < 0 ? -x : x;
}

static int Limit(int x, int low, int high)
{
    if (x < low) return low;
    if (x > high) return high;
    return x;
}

int Line_RunSpeed(void)
{
    return Limit(g_car_speed, LC_SPEED_MIN, LC_SPEED_CAP);
}

uint32_t Line_OdoMm(void)
{
    return distance_x100 / 100U;
}

void Line_ControlReset(uint32_t now)
{
    drive_speed = base_speed = Line_RunSpeed();
    exit_ticks = 0;
    turn_recover_ticks = 0;
    odo_speed = 0;
    start_ms = now;
    distance_x100 = 0;
    last_error = last_turn = last_count = 0;
    bend_ticks = edge_brake = soft_edge = center_ticks = 0;
    bend_kind = HOLD;
    direction = 1;
    change_x16 = pd_ready = straight_ticks = 0;

    black_ticks = have_marker = 0;
    black_start_ms = marker_mm = 0;
    ring_state = RING_NONE;
    fork_ticks = 0;
    fork_phase = SEEK_RETURN;
    main_ticks = return_seen = edge_run = opposite_ticks = 0;
    exit_target = exit_center_run = exit_white_run = 0;
    coast_used = coast_active = 0;
    coast_start = 0;
    ring_event = 0;
    fork_mm = guide_start = last_attempt_mm = 0;
    guiding = guide_seen = guide_center = 0;
    action = HOLD;
    white_ticks = 0;
    action_ms = now;
    action_mm = 0;
    pivot_active = 0;
    pivot_ms = stop_white_ms = 0;
    brake_pending = brake_active = 0;
    brake_start_ms = 0;

    samples = error_squared = swings = last_sign = saturated = 0;
    straight_sum = straight_count = 0;
    g_line_snap_e = g_line_snap_steer = g_line_snap_cnt = 0;
    g_line_snap_state = LC_NORMAL;
    g_line_black_evt = g_line_black_ms = 0;
}

/* 只在黑线中间有白点时选支。弯道连续压住三路不会触发。 */
static int Line_Branch(uint32_t now, int center_black, int first, int last, int count)
{
    uint32_t travel = Line_OdoMm() - fork_mm;
    int side, split;

    if (ring_state == RING_ENTER || ring_state == RING_EXIT) return TRACK_LINE;
    if (ring_state == RING_INSIDE && travel > LC_RING_MAX_MM)
    {
        ring_state = RING_NONE;
        fork_ticks = 0;
        last_attempt_mm = Line_OdoMm();
        return TRACK_LINE;
    }

    side = ring_state == RING_INSIDE ? -LC_RING_DIR : LC_RING_DIR;
    /* Two separated groups; a contiguous three-sensor corner is not a fork. */
    split = (count == 2 || (count == 3 && ring_state != RING_NONE) ||
             (count == 3 && fork_phase == SEEK_ENTRY)) &&
            last - first + 1 > count &&
            (side > 0 ? last > 2 : first < 2);
    if (!side || black_ticks || count >= 4 ||
        (last_attempt_mm && Line_OdoMm() - last_attempt_mm <= RING_REARM_MM) ||
        (ring_state == RING_INSIDE && travel < LC_RING_EARLY_MM))
    {
        fork_phase = SEEK_RETURN;
        main_ticks = fork_ticks = 0;
        return TRACK_LINE;
    }

    if (ring_state == RING_NONE)
    {
        uint32_t distance = Line_OdoMm() - return_mm;
        int centered = count == 1 && first == 2;
        int separated = count == 2 && last - first > 1;
        int opposite = count == 1 && (first - 2) * side < 0;
        /* A solid corner or a sustained gap breaks the pair of junctions. */
        if ((count == 3 && last - first == 2) ||
            (!count && white_ticks + 1 >= LC_LOST_DEBOUNCE) ||
            (fork_phase != SEEK_RETURN && distance > ENTRY_WINDOW_MM))
        {
            fork_phase = SEEK_RETURN;
            main_ticks = fork_ticks = edge_run = 0;
            return TRACK_LINE;
        }
        if (fork_phase == SEEK_RETURN)
        {
            if (separated)
            {
                /* All six two-mark patterns can start observation. */
                fork_phase = main_ticks >= 3 ? PASS_RETURN : CHECK_RETURN;
                return_mm = Line_OdoMm();
                return_ms = now;
                required_hits = bend_ticks ? RETURN_STRONG_TICKS : RETURN_CONFIRM_TICKS;
                return_seen = 1;
                main_ticks = edge_run = 0;
                return fork_phase == PASS_RETURN;
            }
            if (!centered) main_ticks = 0;
            else if (main_ticks < 3) main_ticks++;
            return TRACK_LINE;
        }
        if (fork_phase == CHECK_RETURN || fork_phase == PASS_RETURN)
        {
            if (!centered) main_ticks = 0;
            else if (main_ticks < 3) main_ticks++;
            if (separated)
            {
                if (return_seen < RETURN_STRONG_TICKS) return_seen++;
            }
            else if (fork_phase == CHECK_RETURN)
                return_seen = 0;

            if (fork_phase == CHECK_RETURN)
            {
                if (return_seen >= required_hits || main_ticks >= 3)
                {
                    fork_phase = PASS_RETURN;
                    if (main_ticks >= 3) return_seen = LC_FORK_TICKS;
                }
                else if (now - return_ms >= RETURN_PROBE_MS)
                    fork_phase = SEEK_RETURN;
                return TRACK_LINE;
            }
            if (return_seen < LC_FORK_TICKS && now - return_ms >= RETURN_PROBE_MS)
            {
                fork_phase = SEEK_RETURN;
                return TRACK_LINE;
            }
            /* A sustained split can clear onto a single off-center line.
               Require a separate run of single hits, never count split frames twice. */
            if (opposite && return_seen >= RETURN_STRONG_TICKS)
            {
                if (edge_run <= RETURN_EDGE_LIMIT) edge_run++;
            }
            else edge_run = 0;
            if (return_seen >= LC_FORK_TICKS && distance >= RETURN_CLEAR_MM &&
                (main_ticks >= 3 || edge_run >= RETURN_EDGE_TICKS))
                fork_phase = SEEK_ENTRY;
            if (edge_run && edge_run <= RETURN_EDGE_LIMIT) return SOFT_MAIN;
            return separated || (now - return_ms < RETURN_PROBE_MS && count == 1 &&
                                 (first - 2) * side > 0);
        }
        if (edge_run && opposite && edge_run < RETURN_EDGE_LIMIT)
        {
            edge_run++;
            fork_ticks = 0;
            return SOFT_MAIN;
        }
        edge_run = 0;
    }
    /* 01010 is three islands, not a two-way split. */
    if (count == 3 && center_black && first == 0 && last == 4)
        split = 0;
    if (!split)
    {
        fork_ticks = 0;
        return TRACK_LINE;
    }
    /* Early exits need a persistent split across the center, not just an edge. */
    if (ring_state == RING_INSIDE && travel < LC_RING_MIN_MM)
    {
        if (!center_black)
        {
            fork_ticks = 0;
            return TRACK_LINE;
        }
        if (++fork_ticks < LC_FORK_TICKS + 1) return TRACK_LINE;
    }
    else if (++fork_ticks < LC_FORK_TICKS) return TRACK_LINE;
    fork_ticks = opposite_ticks = 0;

    fork_phase = SEEK_RETURN;
    main_ticks = 0;
    ring_state = ring_state == RING_INSIDE ? RING_EXIT : RING_ENTER;
    exit_target = exit_center_run = exit_white_run = 0;
    coast_used = coast_active = 0;
    guiding = 1;
    guide_start = now;
    last_attempt_mm = Line_OdoMm();
    guide_seen = guide_center = 0;
    bend_ticks = center_ticks = straight_ticks = exit_ticks = 0;
    edge_brake = soft_edge = pd_ready = 0;
    direction = side;
    return TRACK_LINE;
}

static int Line_GetError(const char *s, int *count, int *first, int *last)
{
    int i, sum = 0;
    *count = 0;
    *first = *last = -1;
    for (i = 0; i < LINE_SENSOR_NUM; i++)
    {
        if (s[i] != '0') continue;
        if (*first < 0) *first = i;
        *last = i;
        sum += (i - 2) * 10;
        (*count)++;
    }
    return *count ? sum / *count : 0;
}

static int Line_PD(int error, int count)
{
    int size = Abs(error);
    int p = 0, d, extra;

    /* P 看偏离程度。小偏差扣掉死区，大偏差额外加强。 */
    if (size > LC_ERR_DEADBAND)
        p = (size - LC_ERR_DEADBAND) * LC_KP / 10;
    if (size > LC_KP_KNEE)
        p += (size - LC_KP_KNEE) * LC_KP_HI / 10;
    if (error < 0) p = -p;

    /* D 保留上次变化量的 80%，新变化占 20%。放大 16 倍减少整数截断。 */
    if (pd_ready && count == 1 && last_count == 1 && error == 0 && last_error == 0)
        change_x16 = change_x16 * 2 / 3;  /* 连续两拍仅中探头见线，逐步收掉残余差速 */
    else if (pd_ready)
        change_x16 = (8 * change_x16 + 2 * (error - last_error) * 16) / 10;
    else
        change_x16 = 0;             /* 刚起步或重新压线，第一拍只用 P */
    pd_ready = 1;
    change_x16 = Limit(change_x16, -6 * 16, 6 * 16);
    d = change_x16 * LC_KD / 16;

    /* 探头突然跳到最外侧时，压低过大的 D，避免猛打方向。 */
    extra = Abs(d) - 8;
    if (extra > 0)
    {
        int value = 8 + extra * 8 / (extra + 8);
        d = d < 0 ? -value : value;
    }

#if LC_TRACE_ENABLE
    g_line_snap_p = (int8_t)p;
    g_line_snap_d = (int8_t)d;
#endif
    return p + d;
}

static void Line_Record(int error, int turn, int limit)
{
    int sign = 0;

    samples++;
    error_squared += error * error;
    if (Abs(turn) >= limit) saturated++;
    if (error > LC_ERR_DEADBAND) sign = 1;
    if (error < -LC_ERR_DEADBAND) sign = -1;
    if (sign != 0)
    {
        if (last_sign != 0 && last_sign != sign) swings++;
        last_sign = sign;
    }
    if (Abs(error) <= LC_GAP_MAX_E)
    {
        straight_sum += turn;
        straight_count++;
    }
}

/* 连续两次看到同侧边缘，第二次只剩最外探头时，内轮短暂刹车。 */
static void Line_EdgeBrake(int *left, int *right)
{
    int outer = 2 * drive_speed - LC_WHEEL_MIN;
    *left  = direction > 0 ? outer : 0;
    *right = direction > 0 ? 0 : outer;
}

/* 重新见黑就收掉反转。连续两拍靠近中心，才结束上一弯的方向记忆。 */
static void Line_RememberBend(int error, int count)
{
    int side = error > 0 ? 1 : -1;
    int wide = ((count == 3 && Abs(error) == 10) ||
                           (count == 4 && Abs(error) == 5));

    if (bend_ticks > 0) bend_ticks--;
    if (white_ticks >= LC_LOST_DEBOUNCE &&
        (action == PIVOT || action == EDGE || action == CORNER))
    {
        bend_kind = action;
        bend_ticks = LC_CORNER_MEMORY;
    }
    /* 急转后已靠近中心，窄线再跨到另一侧时，当拍按新偏差纠偏。 */
    if (bend_ticks && bend_kind != CORNER && center_ticks > 0 &&
        count <= 2 && error * direction < 0)
        bend_ticks = 0;

    /* 进直角前可能先扫回中线，保留入口记忆；转过弯后才用回中判出弯。 */
    if (bend_ticks && count <= 2 && Abs(error) <= LC_GAP_MAX_E)
    {
        if (bend_kind != CORNER && ++center_ticks >= 2) bend_ticks = 0;
        return;
    }
    center_ticks = 0;
    if (Abs(error) <= LC_ERR_DEADBAND) return;

    /* 单拍反侧窄线可能是旧线尾部。新直角和已确认的分叉立即响应。 */
    if (bend_ticks && side != direction && !wide &&
        (white_ticks || last_error * direction > -10))
        return;

    /* 直角转到一半擦过同侧探头，再丢线时继续转，不重新前冲。 */
    if (bend_ticks && side == direction && bend_kind == PIVOT)
    {
        bend_ticks = LC_CORNER_MEMORY;
        return;
    }
    if (wide)
    {
        bend_kind = CORNER;
        bend_ticks = LC_CORNER_MEMORY;
    }
    else if (Abs(error) >= LC_EDGE_ENTER_E || (bend_ticks && Abs(error) >= 10))
    {
        /* 11000 -> 11100 -> 11110 仍是同一个右直角。 */
        if (bend_ticks && bend_kind == CORNER && side == direction)
        {
            bend_ticks = LC_CORNER_MEMORY;
            return;
        }
        /* 普通巡线第一次扫到外侧仍立即纠偏，连续同侧偏离才记为折角。 */
        if (bend_ticks || (!white_ticks && last_error * side >= 10))
        {
            bend_kind = EDGE;
            bend_ticks = LC_CORNER_MEMORY;
        }
    }
    direction = side;
}

static void Line_Normal(int error, int count, int *left, int *right)
{
    int turn = Line_PD(error, count);
    int limit;

    /* 急转后刚扫到窄线，先收差速，避免内轮再次刹停。 */
    if (count >= 3)
        exit_ticks = 0;
    else if (white_ticks >= LC_LOST_DEBOUNCE && (action == PIVOT || action == EDGE))
        exit_ticks = LC_EXIT_SOFT_TICKS;
    else if (exit_ticks <= LC_EXIT_SOFT_TICKS - LC_EXIT_EDGE_TICKS &&
             Abs(error) >= LC_EDGE_ENTER_E)
        exit_ticks = 0;

    /* 刚经历真实丢线后重新见黑：延长低速收敛，不让旋转惯性在提速后继续放大。 */
    if (white_ticks >= LC_LOST_DEBOUNCE && (action == PIVOT || action == EDGE))
        turn_recover_ticks = LC_TURN_RECOVER_TICKS;

    Line_RememberBend(error, count);
    if (bend_ticks > 0 || turn_recover_ticks > 0)
        drive_speed = Limit(base_speed, 0, LC_BEND_SPEED);
    else if (drive_speed < base_speed)
        drive_speed = Limit(drive_speed + LC_EXIT_STEP, 0, base_speed);
    /* 降速时用独立上限折中：比原力度小，但比随速度一起缩小更大。 */
    limit = base_speed - LC_WHEEL_MIN;
    if (drive_speed < base_speed && limit > LC_BEND_TURN_LIMIT)
        limit = LC_BEND_TURN_LIMIT;
    if (exit_ticks && limit > LC_EXIT_TURN_LIMIT) limit = LC_EXIT_TURN_LIMIT;

    /* 只限制中心附近的尖峰，保留持续偏差的修正能力。 */
    if (count == 4 && Abs(error) == 5)
        turn = direction * (drive_speed / 2);
    else if (Abs(error) <= 5)
        turn = Limit(turn * 3 / 4, -LC_CENTER_LIMIT, LC_CENTER_LIMIT);
    else if (count == 1 && Abs(error) == 10)
    {
        int cap = bend_ticks ? LC_BEND_STEP_LIMIT : LC_STEP_LIMIT;
        turn = Limit(turn, -cap, cap);
    }
    /* 回中时 D 可以减小转向，但不能让仍在右侧的黑线触发左转，反之亦然。 */
    if (turn * error < 0 || (bend_ticks && turn * direction < 0 && error != 0))
        turn = 0;
    turn = Limit(turn, -limit, limit);

    if (Abs(error) <= LC_GAP_MAX_E && count <= 2)
    {
        if (straight_ticks < LC_GAP_STRAIGHT_TICKS) straight_ticks++;
    }
    else if (straight_ticks == LC_GAP_STRAIGHT_TICKS && count == 1 && Abs(error) == 10)
    {
        /* 长直道偶尔跳一格，重新居中半段时间后仍可跨断路。连续偏离则清零。 */
        straight_ticks /= 2;
    }
    else
        straight_ticks = 0;

    /* Inner sensor -> white -> same-side outer sensor can be straight-line drift. */
    if (count != 1 || Abs(error) != 20 ||
        (bend_ticks && (bend_kind == CORNER || bend_kind == PIVOT)))
        soft_edge = 0;
    else if (white_ticks || last_error != error)
        soft_edge = white_ticks && last_count == 1 && last_error == error / 2;

    edge_brake = !soft_edge && !exit_ticks && count == 1 && error * direction == 20 &&
                 Abs(last_error) >= LC_EDGE_ENTER_E && error * last_error > 0 &&
                 white_ticks < LC_LOST_DEBOUNCE;
    if (edge_brake)
        Line_EdgeBrake(left, right);
    else
    {
        *left = drive_speed + turn;
        *right = drive_speed - turn;
    }

    if (exit_ticks) exit_ticks--;
    if (turn_recover_ticks > 0) turn_recover_ticks--;
    last_error = error;
    last_count = count;
    last_turn = turn;
    Line_Record(error, turn, limit);
}

/* 全黑时直行。第一条横线记位置，第二条间距符合赛道图时停车。 */
static LC_State_t Line_Black(uint32_t now, int *left, int *right)
{
    uint32_t here = Line_OdoMm();
    uint32_t spacing = here - marker_mm;
    exit_ticks = 0;

    if (black_ticks == 0) black_start_ms = now;
    black_ticks++;
    if (black_ticks == LC_BAND_TICKS)
    {
        if (here >= LC_FINISH_MIN_MM &&
            (!LC_FINISH_PAIR || (have_marker && spacing >= LC_PAIR_MIN_MM &&
                                 spacing <= LC_PAIR_MAX_MM)))
            return LC_FINISH;

        marker_mm = here;
        have_marker = 1;
    }

    pd_ready = straight_ticks = edge_brake = soft_edge = center_ticks = 0;
    if (black_ticks >= LC_BAND_TICKS) bend_ticks = 0;
    else if (bend_ticks > 0) bend_ticks--;
    last_turn = last_error = 0;
    last_count = LINE_SENSOR_NUM;
    *left = *right = drive_speed;
    return LC_NORMAL;
}

static LC_State_t Line_Lost(uint32_t now, int *left, int *right)
{
    uint32_t travel, elapsed;
    int at_edge = Abs(last_error) >= LC_EDGE_ENTER_E;
    exit_ticks = 0;

    if (!last_count) return LC_GIVEUP;  /* 发车时全白，电机不启动 */
    pd_ready = center_ticks = 0;
    if (white_ticks == 0)
    {
        action_ms = now;
        action_mm = Line_OdoMm();
        if (guiding)
            action = HOLD;
        else if (bend_ticks > 0)
            action = bend_kind;
        /* 外侧窄线紧接全白时保留急转能力，短暂漏检不写入弯道记忆。 */
        else if (last_count <= 2 && last_error * direction >= LC_EDGE_ENTER_E)
            action = EDGE;
        else if (straight_ticks >= LC_GAP_STRAIGHT_TICKS &&
                 (ring_state == RING_NONE || ring_state == RING_ENTER))
            action = GAP;
        else
            action = HOLD;
    }
    white_ticks++;
    elapsed = now - action_ms;
    travel = Line_OdoMm() - action_mm;
    if (elapsed >= LC_WHITE_MAX_MS) return LC_GIVEUP;
    if ((action == HOLD || LC_STRICT_STOP) && elapsed >= LC_LOST_STOP_MS)
        return LC_GIVEUP;
    /* 首次直角仍按距离前移。急转后重新见线又漏检，先等待相邻探头接回。 */
    if (!pivot_active && (action == EDGE || action == PIVOT) &&
        elapsed < (at_edge ? LC_EDGE_SOFT_MS : LC_EDGE_CENTER_MS))
    {
        int cap = at_edge ? LC_STEP_LIMIT : LC_SEARCH_STEER;
        int keep = direction * Limit(last_turn * direction, 0, cap);
        *left = drive_speed + keep;
        *right = drive_speed - keep;
        if (white_ticks < LC_LOST_DEBOUNCE) return LC_NORMAL;
        straight_ticks = bend_ticks = 0;
        return LC_LOST;
    }

    if (white_ticks < LC_LOST_DEBOUNCE)
    {
        /* 直道漏检轻修，折角不能突然松掉转向。 */
        int keep = last_error == 0 ? 0 : Limit(last_turn / 2, -8, 8);
        if (edge_brake)
        {
            Line_EdgeBrake(left, right);
            return LC_NORMAL;
        }
        if (bend_ticks > 0 || action == EDGE)
        {
            keep = direction * (drive_speed / 3);
            if (last_turn * direction > drive_speed / 3)
                keep = last_turn;
        }
        *left = drive_speed + keep;
        *right = drive_speed - keep;
        return LC_NORMAL;
    }
    straight_ticks = bend_ticks = 0;
    if (action == HOLD)
    {
        int turn = 0;
        /* 仅凭最后的窄线判断方向。居中或宽线消失时不猜左右。 */
        if (elapsed >= LC_LOST_DEBOUNCE * LC_TICK_MS &&
            elapsed < LC_SEARCH_END_MS && last_count <= 2 &&
            Abs(last_error) > LC_ERR_DEADBAND)
        {
            turn = last_error > 0 ? LC_SEARCH_STEER : -LC_SEARCH_STEER;
            if (elapsed >= LC_SEARCH_BACK_MS) turn = -turn;
        }
        *left = LC_SPEED_MIN + turn;
        *right = LC_SPEED_MIN - turn;
        return LC_LOST;
    }
    if (action == GAP)
    {
        *left = *right = base_speed;
        return LC_LOST;
    }

    if (action == CORNER)
    {
        /* 已沿同侧滑到最外沿就直接转，否则先补偿探头到轮轴的距离。 */
        if (Abs(last_error) < LC_EDGE_ENTER_E && travel < LC_CORNER_ADV_MM)
        {
            int turn = direction * (drive_speed / 2);
            *left = drive_speed + turn;
            *right = drive_speed - turn;
            return LC_LOST;
        }
        action = PIVOT;
    }

    /* 保留 EDGE/PIVOT 来源用于出弯和日志，共用急转指令和超时。 */
    if (!pivot_active)
    {
        pivot_active = 1;
        pivot_ms = now;
    }
    if (now - pivot_ms >= LC_PIVOT_MS) return LC_GIVEUP;
    /* Keep confirmed corners and all active ring phases on the original pair. */
    if (action == EDGE && ring_state == RING_NONE)
    {
        *left  = direction > 0 ? LC_EDGE_OUTER : LC_EDGE_INNER;
        *right = direction > 0 ? LC_EDGE_INNER : LC_EDGE_OUTER;
        return LC_LOST;
    }
    *left  = direction > 0 ? LC_PIVOT_OUTER : LC_PIVOT_INNER;
    *right = direction > 0 ? LC_PIVOT_INNER : LC_PIVOT_OUTER;
    return LC_LOST;
}

/* A failed exit stays inside. Never restart the ring odometer on failure. */
static void Line_EndGuide(int confirmed)
{
    int entering = ring_state == RING_ENTER;
    exit_target = exit_center_run = exit_white_run = 0;
    coast_used = coast_active = 0;
    if (!confirmed) ring_event = entering ? ENTER_REJECT : EXIT_REJECT;
    else if (!entering) ring_event = EXIT_ACCEPT;
    if (confirmed)
    {
        ring_state = entering ? RING_INSIDE : RING_NONE;
        fork_mm = last_attempt_mm = Line_OdoMm();
        fork_ticks = 0;
    }
    else
    {
        ring_state = entering ? RING_NONE : RING_INSIDE;
        last_attempt_mm = Line_OdoMm();
    }
    fork_ticks = opposite_ticks = 0;
    guiding = guide_seen = guide_center = 0;
}

/* Entry and exit mirror each other. A split alone cannot prove capture. */
static int Line_RingTurn(uint32_t now, int count, int error, int split)
{
    int side, offset, turn;
    uint32_t elapsed;
    if (ring_state != RING_ENTER && ring_state != RING_EXIT) return 0;
    if (count == LINE_SENSOR_NUM)
    {
        Line_EndGuide(0);
        return 0;
    }
    elapsed = now - guide_start;
    side = ring_state == RING_ENTER ? LC_RING_DIR : -LC_RING_DIR;
    offset = error * side;
    turn = base_speed - LC_WHEEL_MIN;
    /* Only bridge a direct far-to-opposite-inner jump during entry.
       Start before 180 ms only. Equal wheels may bridge the deadline
       until 200 ms exclusive, never a longer forced turn. */
    if (ring_state == RING_ENTER && count == 1 && offset == -10 &&
        LC_RING_DIR != 0 && elapsed < RING_CONFIRM_MS)
    {
        if (!coast_used && guiding && elapsed < LC_RING_ENTER_GUIDE_MS &&
            last_count == 1 && last_error * side == 20 && !white_ticks)
        {
            coast_start = now;
            coast_active = coast_used = 1;
        }
        if (coast_active && now - coast_start < ENTRY_COAST_MS &&
            elapsed < LC_RING_ENTER_GUIDE_MS + 2U * LC_TICK_MS)
        {
            guide_seen = guide_center = 0;
            opposite_ticks = 1;
            return 0; /* guiding remains true: equal wheel commands */
        }
    }
    coast_active = 0;
    if (elapsed >= (ring_state == RING_ENTER ? LC_RING_ENTER_GUIDE_MS :
                                              LC_RING_EXIT_GUIDE_MS))
        guiding = 0;

    /* Ignore straddled forks. Release steering if the line crosses to the
       opposite side or disappears, without forcing a reverse turn. */
    if (guiding && !split && count && offset <= -10)
    {
        if (++opposite_ticks >= 2) guiding = 0;
        turn = 0;
    }
    else opposite_ticks = 0;
    if (!count && white_ticks + 1 >= LC_LOST_DEBOUNCE) guiding = 0;
    if (!split && count && offset < 0) turn = 0;

    /* Require a near-side mark before a stable, single center mark. */
    if (split || (count && offset <= -10) ||
        (!count && white_ticks + 1 >= LC_LOST_DEBOUNCE))
        guide_seen = 0;
    else if ((count == 1 && offset == 10) || (count == 2 && offset == 5))
    {
        guide_seen = 1;
        turn = count == 1 ? LC_STEP_LIMIT : LC_CENTER_LIMIT;
    }

    if (!split && count == 1 && offset == 20) guide_seen = 1;
    if (count == 1 && error == 0)
    {
        turn = 0;
        if (ring_state == RING_ENTER && guide_seen &&
            ++guide_center >= RING_CENTER_TICKS)
        {
            Line_EndGuide(1);
            return 0;
        }
    }
    else
        guide_center = 0;
    /* 出环必须先在出口侧看到目标线，再连续5拍仅中探头压线。
       目标线捕获后的短暂全白只冻结计数；超时、反向或分叉则作废。
       入环仍沿用上面的3拍快速确认，两套判据不再互相绕过。 */
    if (ring_state == RING_EXIT && elapsed < RING_CONFIRM_MS)
    {
        if (split || count >= 3 || (count && offset <= -10))
        {
            exit_target = exit_center_run = exit_white_run = 0;
        }
        else if (!count)
        {
            if (exit_target)
            {
                if (exit_white_run < RING_EXIT_WHITE_TICKS)
                    exit_white_run++;
                else
                    exit_target = exit_center_run = exit_white_run = 0;
            }
        }
        else if (count == 1 && error == 0)
        {
            exit_white_run = 0;
            if (exit_target && exit_center_run < RING_EXIT_CENTER_TICKS)
                exit_center_run++;
            if (exit_target && exit_center_run >= RING_EXIT_CENTER_TICKS)
            {
                Line_EndGuide(1);
                return 0;
            }
        }
        else
        {
            exit_center_run = 0;
            exit_white_run = 0;
            if (count == 1 && offset >= 10)
                exit_target = 1;
        }
    }
    if (elapsed >= RING_CONFIRM_MS) Line_EndGuide(0);
    return guiding ? side * turn : 0;
}

/* Ring bends only. Keep a braked wheel stopped and preserve small PD corrections. */
static void Line_SoftenRingBend(int *left, int *right)
{
    int diff = *left - *right;
    int trim;
    if (ring_state != RING_INSIDE || Abs(diff) < 20) return;
    if (!*left || !*right)
    {
        *left -= *left / 10;
        *right -= *right / 10;
        return;
    }
    trim = diff / 20;
    *left -= trim;
    *right += trim;
}

LC_State_t Line_ControlStep(const char *s, uint32_t now, int *left, int *right)
{
    int count, error, turn, first, last;
    LC_State_t state = Line_ControlState();

    *left = *right = 0;
    if (state == LC_FINISH || state == LC_GIVEUP) return state;

    /* 用上一拍两轮平均指令估算前进量，转向时不按直道速度累计。 */
    distance_x100 += (uint32_t)odo_speed * LC_ODO_PER_SPEED / 10U;
    ring_event = 0;
    error = Line_GetError(s, &count, &first, &last);
    int branch = Line_Branch(now, s[2] == '0', first, last, count);
    if (branch == HOLD_MAIN) error = 0;
    else if (branch == SOFT_MAIN) error = Limit(error, -5, 5);
    if (count < LINE_SENSOR_NUM && black_ticks > 0)
    {
        g_line_black_ms = now - black_start_ms;
        g_line_black_evt = 1;
        black_ticks = 0;
    }

#if LC_TRACE_ENABLE
    g_line_snap_p = g_line_snap_d = 0;
    g_line_snap_v = (int16_t)base_speed;
#endif

    turn = Line_RingTurn(now, count, error, last - first + 1 > count && count > 0);
    if (now - start_ms >= LC_RUN_TIMEOUT_MS)
        state = LC_GIVEUP;
    else if (count == LINE_SENSOR_NUM)
        state = Line_Black(now, left, right);
    else if (guiding)
    {
        /* Run the existing white timer without letting a second turn take over. */
        state = count ? LC_NORMAL : Line_Lost(now, left, right);
        if (count)
        {
            last_count = count;
            last_error = error;
        }
        last_turn = turn;
        /* 入环引导沿用降速后的 drive_speed；出环引导保持原基准。 */
        {
            int guide_speed = (ring_state == RING_ENTER) ? drive_speed : base_speed;
            *left = guide_speed + turn;
            *right = guide_speed - turn;
        }
    }
    else if (count == 0)
        state = Line_Lost(now, left, right);
    else
    {
        Line_Normal(error, count, left, right);
        state = LC_NORMAL;
    }

    if (state == LC_GIVEUP || state == LC_FINISH)
    {
        ring_state = RING_NONE;
        fork_phase = SEEK_RETURN;
        exit_target = exit_center_run = exit_white_run = 0;
        coast_used = coast_active = 0;
        guiding = guide_seen = guide_center = fork_ticks = 0;
        *left = *right = 0;
    }
    if (state == LC_GIVEUP && last_count && now - start_ms < LC_RUN_TIMEOUT_MS)
        stop_white_ms = now - action_ms;

    /* 只要五路中有一路压黑，下次全白就从头计时。 */
    /* pivot_active survives until the first frame back on the line.
       Only a confirmed corner can arm the brake, never an EDGE search. */
    if (state == LC_FINISH || state == LC_GIVEUP || guiding || ring_state == RING_INSIDE ||
        count >= 3 || (pivot_active && !count))
        brake_pending = brake_active = 0;
    else if (pivot_active && action == PIVOT)
    {
        brake_pending = 1;
        brake_start_ms = now;
    }

    if (brake_pending)
    {
        if (now - brake_start_ms >= LC_EXIT_SOFT_TICKS * LC_TICK_MS)
            brake_pending = 0;
        else if (count == 1 && error == 0)
        {
            brake_pending = 0;
            brake_active = 1;
            brake_start_ms = now;
        }
    }
    if (brake_active)
    {
        if (now - brake_start_ms < LC_PIVOT_BRAKE_MS)
            *left = *right = 0;
        else
            brake_active = 0;
    }
    if (count > 0) white_ticks = pivot_active = 0;
    Line_SoftenRingBend(left, right);
    odo_speed = Limit((*left + *right) / 2, 0, LC_SPEED_CAP);
    g_line_snap_cnt = (uint8_t)count;
    g_line_snap_e = (int16_t)last_error;
    g_line_snap_steer = (int16_t)((*left - *right) / 2);
    g_line_snap_state = (uint8_t)state;
    return state;
}

LC_State_t Line_ControlState(void)
{
    return (LC_State_t)g_line_snap_state;
}

/* 只在停车后的主循环里显示，不在控制中断中打印。 */
const char *Line_StopReason(void)
{
    if (!last_count) return "Start";
    if (!stop_white_ms) return "Timeout";
    if (stop_white_ms >= LC_WHITE_MAX_MS) return "White";
    if (action == CORNER || action == PIVOT) return direction > 0 ? "R90" : "L90";
    if (action == EDGE) return direction > 0 ? "R-Edge" : "L-Edge";
    return "Line";
}

uint32_t Line_StopWhiteMs(void)
{
    return stop_white_ms;
}

int Line_ControlErr(void)
{
    return g_line_snap_e;
}

uint32_t Line_ControlBlackMs(uint32_t now)
{
    return black_ticks ? now - black_start_ms : 0;
}

/* 停车后供串口 SCORE 使用。 */
int Line_StraightSteerX10(void)
{
    return straight_count ? straight_sum * 10 / straight_count : 0;
}

void Line_Score(int *n, int *rms_e, int *osc, int *sat_pct, int *trim_x100)
{
    int mean = samples ? error_squared / samples : 0;
    int rms = 0;

    /* 偏差最大 20，求整数平方根最多循环 20 次。 */
    while ((rms + 1) * (rms + 1) <= mean) rms++;
    if (n) *n = samples;
    if (rms_e) *rms_e = rms;
    if (osc) *osc = swings;
    if (sat_pct) *sat_pct = samples ? saturated * 100 / samples : 0;
    if (trim_x100) *trim_x100 = 0;
}
