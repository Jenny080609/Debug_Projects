#include "line.h"
#include "motor.h"

/* ================= 5 路传感器引脚定义 =================
 * OUT1 -> PB0
 * OUT2 -> PB1
 * OUT3 -> PB5
 * OUT4 -> PB3
 * OUT5 -> PB4
 * ====================================================== */
#define S1_PORT   GPIOB
#define S1_PIN    GPIO_PIN_0

#define S2_PORT   GPIOB
#define S2_PIN    GPIO_PIN_1

#define S3_PORT   GPIOB
#define S3_PIN    GPIO_PIN_5

#define S4_PORT   GPIOB
#define S4_PIN    GPIO_PIN_3

#define S5_PORT   GPIOB
#define S5_PIN    GPIO_PIN_4

/* 保存 5 位状态 + 结束符 */
static char line_state[LINE_SENSOR_NUM + 1];

/* ==================================================================
 * 初始化：GPIOB 时钟 + 关闭 JTAG（PB3/PB4 复位后是 JTAG 引脚）
 * ================================================================== */
void Line_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* PB3=JTDO、PB4=NJTRST 默认被 JTAG 占用
     * 关闭 JTAG、保留 SWD（PA13/PA14），才能把 PB3/PB4 当普通输入使用
     */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    GPIO_InitStruct.Pin  = S1_PIN | S2_PIN | S3_PIN | S4_PIN | S5_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;          /* 上拉输入 */
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* ==================================================================
 * 读取 5 路传感器
 * 低电平(RESET) = 压黑线 = '0'
 * 高电平(SET)   = 白底   = '1'
 * ================================================================== */
const char *Line_ReadSensors(void)
{
    line_state[0] = (HAL_GPIO_ReadPin(S1_PORT, S1_PIN) == GPIO_PIN_RESET) ? '0' : '1';
    line_state[1] = (HAL_GPIO_ReadPin(S2_PORT, S2_PIN) == GPIO_PIN_RESET) ? '0' : '1';
    line_state[2] = (HAL_GPIO_ReadPin(S3_PORT, S3_PIN) == GPIO_PIN_RESET) ? '0' : '1';
    line_state[3] = (HAL_GPIO_ReadPin(S4_PORT, S4_PIN) == GPIO_PIN_RESET) ? '0' : '1';
    line_state[4] = (HAL_GPIO_ReadPin(S5_PORT, S5_PIN) == GPIO_PIN_RESET) ? '0' : '1';

    line_state[LINE_SENSOR_NUM] = '\0';          /* 字符串结束符 */

    return line_state;
}

/* 5 路全部压黑线（"00000"）：通常是一条横向起跑线 / 十字标记 */
uint8_t Line_IsAllBlack(void)
{
    uint8_t i;
    const char *s = Line_ReadSensors();

    for (i = 0; i < LINE_SENSOR_NUM; i++)
    {
        if (s[i] != '0') return 0;
    }
    return 1;
}

/* 5 路全部在白底（"11111"）：脱线 */
uint8_t Line_IsAllWhite(void)
{
    uint8_t i;
    const char *s = Line_ReadSensors();

    for (i = 0; i < LINE_SENSOR_NUM; i++)
    {
        if (s[i] != '1') return 0;
    }
    return 1;
}

/* ==================================================================
 * 循迹控制（阶段 1）
 *
 * 核心变化：把"三档开关"换成"连续比例"。
 *   偏差 err  = Σ(权重 × 是否压黑) / 压线路数    -> 车偏了多少 + 偏哪边
 *   转向 steer = Kp × err                        -> 偏得越多，修得越多
 *   左轮 = 基准 + steer ，右轮 = 基准 − steer    -> 永远只有"差速"，不反转
 *
 * 状态机全部改成事件驱动：看传感器退出，不再用固定时间猜。
 * ================================================================== */

volatile uint8_t g_line_tick = 0;   /* 10ms 节拍标志（SysTick 置位） */

static LC_State_t s_state;          /* 当前状态                 */
static uint32_t   s_state_tick;     /* 进入当前状态的时刻       */
static uint32_t   s_start_tick;     /* 发车时刻                 */
static uint32_t   s_black_tick;     /* 黑带起始时刻，0 = 当前不是黑带 */
static int        s_err;            /* 最近一次偏差（x10）      */
static int        s_last_err;       /* 丢线前的最后一次偏差     */
static int        s_dir;            /* 找线方向：+1 右，-1 左   */
static uint8_t    s_armed;          /* 是否允许判终点           */
static uint8_t    s_white_cnt;      /* 连续全白次数（丢线消抖） */
static int        s_last_steer;     /* 上一次正常循迹的转向量   */

/* SysTick 每 1ms 调一次，10 分频出 10ms 节拍 */
void Line_TickIsr(void)
{
    static uint8_t div = 0;

    if (++div >= LINE_TICK_DIV)
    {
        div = 0;
        g_line_tick = 1;
    }
}

void Line_ControlReset(uint32_t now)
{
    s_state      = LC_NORMAL;
    s_state_tick = now;
    s_start_tick = now;
    s_black_tick = 0;
    s_err        = 0;
    s_last_err   = 0;
    s_dir        = 1;
    s_armed      = 0;
    s_white_cnt  = 0;
    s_last_steer = 0;
    g_line_tick  = 0;
}

LC_State_t Line_ControlState(void)
{
    return s_state;
}

int Line_ControlErr(void)
{
    return s_err;
}

uint32_t Line_ControlBlackMs(uint32_t now)
{
    if (s_black_tick == 0) return 0;
    return now - s_black_tick;
}

/* ==================================================================
 * 每个 10ms 调用一次，输入 5 位传感器状态，输出左右轮速度
 * ================================================================== */
LC_State_t Line_ControlStep(const char *s, uint32_t now, int *left, int *right)
{
    /* 左 -> 右 的权重：最左 -2，中间 0，最右 +2 */
    static const int8_t w[LINE_SENSOR_NUM] = { -2, -1, 0, 1, 2 };

    int      i, cnt, sum, e, steer;
    uint32_t dt;

    *left  = 0;
    *right = 0;

    /* ---------- 兜底：单次运行超时，强制停车，避免无限绕圈 ---------- */
    if ((now - s_start_tick) >= LC_MAX_RUN_MS)
    {
        s_state = LC_GIVEUP;
        return s_state;
    }

    /* ---------- 先统计：压黑几路、加权和是多少 ---------- */
    sum = 0;
    cnt = 0;
    for (i = 0; i < LINE_SENSOR_NUM; i++)
    {
        if (s[i] == '0')
        {
            sum += w[i];
            cnt++;
        }
    }

    /* 只要压到线，就清掉丢线消抖计数 */
    if (cnt > 0) s_white_cnt = 0;

    /* ================= 1. 黑带：十字 / 起跑线 / 终点线 ================= */
    if (cnt >= LC_BLACK_BAND_MIN)
    {
        if (s_black_tick == 0) s_black_tick = now;
        dt = now - s_black_tick;

        /* 黑带够长 + 已经跑过一段路 = 终点线 */
        if (s_armed && dt >= LC_FINISH_BLACK_MS &&
            (now - s_start_tick) >= LC_FINISH_MIN_MS)
        {
            s_state = LC_FINISH;
            return s_state;                    /* 输出 0/0，由 main 停车 */
        }

        /* 否则只当十字：直行通过，等传感器自己退出，不定时 */
        s_state = LC_NORMAL;
        *left   = LC_BASE_SPEED;
        *right  = LC_BASE_SPEED;
        return s_state;
    }
    s_black_tick = 0;

    /* ================= 2. 全白：先消抖，再脱线找线 ================= */
    if (cnt == 0)
    {
        /* 刚发车 1s 内全白 = 还没压上起跑线，直行找线，不要乱转 */
        if ((now - s_start_tick) < LC_START_SEARCH_MS)
        {
            s_white_cnt = 0;
            s_state     = LC_NORMAL;
            *left       = LC_BASE_SPEED;
            *right      = LC_BASE_SPEED;
            return s_state;
        }

        /* 消抖：连续 N 次全白才确认真丢线，避免过弯瞬时漏检就跳 LOST */
        if (s_white_cnt < 255) s_white_cnt++;
        if (s_white_cnt < LC_LOST_DEBOUNCE)
        {
            /* 还没确认丢线：沿上一次的转向继续走 30ms，不要突然拉直 */
            s_state = LC_NORMAL;
            *left   = LC_BASE_SPEED + s_last_steer;
            *right  = LC_BASE_SPEED - s_last_steer;
            return s_state;
        }

        /* 确认丢线：记住线在车的哪一侧 */
        if (s_state != LC_LOST)
        {
            s_state      = LC_LOST;
            s_state_tick = now;
            s_dir        = (s_last_err >= 0) ? 1 : -1;
        }

        dt = now - s_state_tick;

        if (dt < LC_LOST_TURN_MS)
        {
            /* 第 1 段：朝丢线方向小半径转回来（继续往前走，不是原地拧） */
            if (s_dir > 0) { *left = LC_LOST_OUTER; *right = LC_LOST_INNER; }
            else           { *left = LC_LOST_INNER; *right = LC_LOST_OUTER; }
        }
        else if (dt < (LC_LOST_TURN_MS + LC_LOST_SWEEP_MS))
        {
            /* 第 2 段：还没找到，反向回扫 */
            if (s_dir > 0) { *left = LC_LOST_INNER; *right = LC_LOST_OUTER; }
            else           { *left = LC_LOST_OUTER; *right = LC_LOST_INNER; }
        }
        else if (dt < (LC_LOST_TURN_MS + LC_LOST_SWEEP_MS + LC_LOST_SPIN_MS))
        {
            /* 第 3 段：原地慢转，把车头扫过一大圈 */
            if (s_dir > 0) { *left = LC_LOST_SPIN_OUTER; *right = LC_LOST_SPIN_INNER; }
            else           { *left = LC_LOST_SPIN_INNER; *right = LC_LOST_SPIN_OUTER; }
        }
        else
        {
            /* 三段都没找到：才放弃停车 */
            s_state = LC_GIVEUP;
        }
        return s_state;
    }

    /* ================= 3. 正常压线：连续比例控制 ================= */
    s_state      = LC_NORMAL;
    s_state_tick = now;

    /* 只要压到过线，就允许后面判终点（用起跑线以外的黑带） */
    if (!s_armed && (now - s_start_tick) >= LC_ARM_MS) s_armed = 1;

    /* 偏差 x10：-20(最左) ~ 0(居中) ~ +20(最右) */
    e          = (sum * 10) / cnt;
    s_err      = e;
    s_last_err = e;

    /* 死区内不修正，防止车在直道上来回抖 */
    if (e > LC_ERR_DEADBAND)
        steer = (e - LC_ERR_DEADBAND) * LC_KP / 10;
    else if (e < -LC_ERR_DEADBAND)
        steer = (e + LC_ERR_DEADBAND) * LC_KP / 10;
    else
        steer = 0;

    /* 差速：偏右 -> 左轮快、右轮慢；偏左相反。两轮都不反转 */
    s_last_steer = steer;            /* 记住它，丢线消抖期间接着用 */
    *left  = LC_BASE_SPEED + steer;
    *right = LC_BASE_SPEED - steer;

    if (*left  > MOTOR_SPEED_MAX) *left  = MOTOR_SPEED_MAX;
    if (*right > MOTOR_SPEED_MAX) *right = MOTOR_SPEED_MAX;
    if (*left  < 0)               *left  = 0;
    if (*right < 0)               *right = 0;

    return s_state;
}
