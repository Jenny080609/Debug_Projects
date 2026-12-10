#include <stdio.h>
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

/* ==================================================================
 * 循迹控制（阶段 1 升级版）
 *
 * 核心：位置式 PID（P + I + D）。
 *   偏差 err  = Σ(权重 × 是否压黑) / 压线路数    -> 车偏了多少 + 偏哪边
 *   比例 P    = Kp × (err − 死区)                -> 偏得越多，修得越多
 *   积分 I    = Ki × Σerr（限幅）                -> 消掉弯道上的恒定偏差
 *   微分 D    = Kd × d(err)/dt（dt 归一化+限幅） -> 抵消车头惯性，抑制过冲
 *   转向 steer = P + I + D（再限幅）
 *   左轮 = 基准 + steer ，右轮 = 基准 − steer    -> 永远只有"差速"，不反转
 *
 * 为什么要加 I：纯 P 在定半径弯道上必须靠"一直偏一点"才能维持转向，
 * 车会稳定贴在外沿约 5mm，看起来就是"沿不准"。I 把这个稳态误差补掉。
 *
 * 状态机全部改成事件驱动：看传感器退出，不再用固定时间猜。
 * ================================================================== */

/* ---- 控制快照（中断写、主循环读，只用于日志） ---- */
volatile int16_t  g_line_snap_e     = 0;
volatile int16_t  g_line_snap_steer = 0;
volatile uint8_t  g_line_snap_cnt   = 0;
volatile uint8_t  g_line_snap_state = 0;
volatile uint8_t  g_line_black_evt  = 0;
volatile uint32_t g_line_black_ms   = 0;

#if LC_TRACE_ENABLE
LC_TraceRec_t     g_trace_buf[LC_TRACE_LEN];
volatile uint32_t g_trace_total = 0;
volatile int8_t   g_line_snap_p = 0;
volatile int8_t   g_line_snap_d = 0;
#endif

static LC_State_t s_state;          /* 当前状态                 */
static uint32_t   s_state_tick;     /* 进入当前状态的时刻       */
static uint32_t   s_start_tick;     /* 发车时刻                 */
static uint32_t   s_black_tick;     /* 黑带起始时刻，0 = 当前不是黑带 */
static uint32_t   s_saw_black;      /* 最近一次看到 5 路全黑的时刻，0 = 还没见过 */
static int        s_err;            /* 最近一次偏差（x10）      */
static int        s_last_err;       /* 丢线前的最后一次偏差     */
static int        s_dir;            /* 找线方向：+1 右，-1 左   */
static uint8_t    s_white_cnt;      /* 连续全白次数（丢线消抖） */
static uint32_t   s_white_tick;     /* 全白起始时刻，0 = 当前不是全白 */
static uint8_t    s_white_cause;    /* 本次全白的成因，进入时判一次（WC_xxx）*/
static uint8_t    s_last_cnt;       /* 最后一次有线的压黑路数，供成因判定     */
static int        s_last_steer;     /* 上一次正常循迹的转向量   */
static int        s_steer_prev;     /* 上一次实际输出的转向量（斜率限制基准） */
static int32_t    s_e_lpf_x16;      /* e 的 16 倍定点低通（τ≈40ms）  */
static int        s_e_prev;         /* 上一拍"滤波后"的 e，供 D 差分  */
static uint8_t    s_lpf_init;       /* 低通初值标志                  */
static int        s_int_x10;        /* 积分累加器（x10 精度，防整数截断丢失） */

/* ---- 终点判定 ---- */
static uint8_t    s_black_ignore;   /* 1 = 当前这根黑带是发车时的起跑线，不算终点 */

/* ---- 极限转向（直角 / 折线 / 尖角）---- */
static uint8_t    s_limit;          /* 1 = 正在极限转向（内轮停转急转） */
static uint32_t   s_limit_tick;     /* 进入极限转向的时刻           */
static int        s_limit_sign;     /* 进入时的偏差符号，用来识别"转过头" */
static int        s_last_abs_e;     /* 上一次的 |偏差|，用来判断"线是否从边缘掉出去" */
static uint8_t    s_limit_cnt;      /* 连续满足进入条件的节拍数（去抖） */
/* ---- 环岛（数边法）----
 * 接点分叉 -> 边数清零 -> 每转一次急弯 +1 -> 再次遇到接点就直行出环。
 * 各环角数不同（六边形中途 5 个、八边形 8 个），所以出口用"再次遇到接点"
 * 而不是"数到固定值"，三种环岛共用一套逻辑。
 */
static uint8_t    s_ring_mode;        /* 0=不在环岛里  1=正在数边            */
static uint8_t    s_ring_edges;       /* 已数到的顶点数                      */
static uint32_t   s_ring_enter_tick;  /* 进环时刻，兜底超时用（必须 32 位）   */
static uint32_t   s_ring_exit_tick;   /* 出环强制直行的起始时刻，0 = 无       */
static int8_t     s_ring_dir;         /* 进环方向：+1 右转 / -1 左转          */
static uint8_t    s_ring_turn;        /* 1 = 正在执行"强制转向进环"           */
static uint32_t   s_ring_turn_tick;   /* 强制转向的起始时刻                   */
static uint8_t    s_junc_cnt;         /* 接点候选已持续的节拍数               */
static uint8_t    s_was_white;        /* 上一拍是否全白，数边靠这个边沿       */

/* ---- 探针：接点/直角事件统计（只打印，不驱动车轮）----
 * 逐拍 printf 一行阻塞约 2.8ms，控制节拍才 10ms，所以改成"一段结束后汇总一行"。
 * 仅在 LC_RING_LOG=1 时编译；日志关闭后这些变量没有引用，包进 #if 可消掉
 * ARMCC 的 #177-D "declared but never referenced" 警告。
 */
#if LC_RING_LOG
static uint8_t    s_probe_active;     /* 1 = 正在一段 cnt>=3 里               */
static uint8_t    s_probe_frames;     /* 这段持续了几拍                       */
static int8_t     s_probe_peak;       /* 这段里 cnt 的最大值（区分十字=5）    */
static int        s_probe_e;          /* 这段里幅度最大的 e（带符号）         */
#endif
/* 全白成因（进入全白的第一拍判定一次，之后整段沿用，不再改判） */
enum
{
    WC_START = 0,   /* 发车窗口内，还没压上起跑线 */
    WC_GAP,         /* 断路缺口：直线进入的         */
    WC_CORNER,      /* 直角 / T 型：刚压过一条横线  */
    WC_EDGE         /* 折角：线从视场边缘溜走的     */
};

/* 巡线基准速度：把菜单值夹在 [LC_SPEED_MIN, LC_SPEED_CAP] 之间。
 * 这样即使 Flash 里存着 60、70，巡线实际也只用 LC_SPEED_CAP，
 * 不会因为"上次调快了"导致这次过弯切角脱线。 */
static int Line_BaseSpeed(void)
{
    int v = (int)g_car_speed;

    if (v > LC_SPEED_CAP) v = LC_SPEED_CAP;
    if (v < LC_SPEED_MIN) v = LC_SPEED_MIN;
    return v;
}

/* 把"按毫秒写的距离判据"换算成当前速度下的毫秒数。
 * 例：LC_GAP_MS=900 是 base=40 时的值；速度降到 20 就自动变 1800ms。
 * 只用于真正衡量"走了多远"的地方（跨缺口、发车找线）。
 * 不要用在扫角上 —— 扫角看的是角度，角速度由固定轮速决定，与 base 无关。 */
static uint32_t Line_ScaleMs(uint32_t ref_ms)
{
    uint32_t v = (uint32_t)Line_BaseSpeed();

    if (v < 1) v = 1;
    return ref_ms * LC_REF_SPEED / v;
}

/* 判定这次全白是哪一种成因。只看进入全白那一刻的状态。 */
static uint8_t Line_WhiteCause(uint32_t now)
{
    if ((now - s_start_tick) < LC_START_SEARCH_MS)
        return WC_START;

    /* 刚压过一条横线（5 路全黑）又变全白 -> 直角 / T 型。
     * 十字不会走到这里：十字后面主线还在，压过去不会全白。
     *
     * !! 必须加 |e| 这道闸，否则折角会被吃掉 !!
     * 折角的拐点也可能短暂 5 路全黑，但折角时线是从侧面拐走的，
     * 压线那一下 |e| 已经在 15 上下；判成直角去直行 300ms（12V 下约 160mm），
     * 就是直接冲出赛道。正对直角时压线那拍 |e| 接近 0，这道闸放行。
     * 读 s_last_abs_e 是对的：黑带分支不更新它，全白这一拍读到的
     * 正是"压线前最后一拍"的偏差。 */
    if (s_saw_black != 0 && (now - s_saw_black) < LC_CORNER_SEEN_MS
        && s_last_abs_e <= LC_CORNER_MAX_E)
        return WC_CORNER;

    /* 线已经被拐走、贴到视场边缘 -> 折角 / 急弯。
     * 这一条必须排在"压黑 3 路"之前：压折角斜穿时常常也是 3~4 路压黑，
     * 只看 cnt 会判成直角直行 300ms；而 |e|>=15 说明线是从侧边溜出去的，
     * 唯一正确的动作是内轮停 + 外轮快，顺着线的方向追。 */
    if (s_last_abs_e >= LC_LIMIT_EDGE)
        return WC_EDGE;

    /* 压着 3 路以上、且线还在中间 -> 车正对着直角，直行越过线宽再扫 */
    if (s_last_cnt >= LC_CORNER_MIN_CNT)
        return WC_CORNER;

    return WC_GAP;
}

/* ================= 环岛状态机 =================
 * 返回 1 = 已经接管左右轮输出；返回 0 = 交回给后面的循迹逻辑。
 * 调用点在 cnt/sum 统计之后、黑带判断之前 —— 它要同时看到 cnt==0 和 cnt>0。
 *
 * 为什么接点判据是"3~4 路压黑之后回落到 1~2 路"而不是"e 到 20"：
 *   接点是主线和两条支线的交汇，平均下来 e 只有 ±10 左右，
 *   而"回落"这个动作能把接点和直角分开 —— 直角后面一定全白，接点后面还有主线。
 * 为什么不判进环方向：两条支线关于主线对称，传感器没有左右信息，
 *   所以方向只能先试一个（LC_RING_DIR_FIRST），转完再看有没有压到线。
 */
static int Line_RingStep(uint32_t now, int cnt, int *left, int *right)
{
    int b = Line_BaseSpeed();

    /* ---------- 保险 1：进环总超时，无条件退出 ---------- */
    if (s_ring_mode && (now - s_ring_enter_tick) >= LC_RING_TIMEOUT_MS)
    {
        s_ring_mode      = 0;
        s_ring_exit_tick = now;
#if LC_RING_LOG
        printf("RING TIMEOUT edges=%d\r\n", s_ring_edges);
#endif
    }

    /* ---------- 出环屏蔽窗口：强制直行，离开接点区 ---------- */
    if (s_ring_exit_tick != 0)
    {
        if ((now - s_ring_exit_tick) < LC_RING_EXIT_MASK_MS)
        {
            *left  = b;
            *right = b;
            return 1;
        }
        s_ring_exit_tick = 0;
    }

    /* ---------- 进环强制转向：主线 -> 环支线约 60° ---------- */
    if (s_ring_turn)
    {
        if ((now - s_ring_turn_tick) < LC_RING_TURN_MS)
        {
            if (s_ring_dir > 0) { *left = LC_RING_TURN_OUTER; *right = LC_RING_TURN_INNER; }
            else                { *left = LC_RING_TURN_INNER; *right = LC_RING_TURN_OUTER; }
            return 1;
        }
        s_ring_turn = 0;
    }

    /* ---------- 数边：全白结束后重新压到线 = 转过一个顶点 ---------- */
    if (cnt == 0)
    {
        s_was_white = 1;
    }
    else if (s_ring_mode && s_was_white)
    {
        s_was_white = 0;
        if (s_ring_edges < 250) s_ring_edges++;
    }

    /* ---------- 接点候选：连续压到 3~4 路（5 路全黑是十字，不参与）---------- */
    if (cnt >= LC_RING_JUNC_CNT && cnt < LC_BLACK_BAND_MIN)
    {
        if (s_junc_cnt < 255) s_junc_cnt++;
        return 0;
    }

    /* ---------- 接点确认：刚才压到 3~4 路，现在回落到主线（没有全白）----------
     * 必须排除 cnt >= LC_BLACK_BAND_MIN：车压向十字时读数会 3 -> 4 -> 5 递进，
     * 不排除的话十字会被当成接点，白白进一次环。 */
    if (s_junc_cnt >= LC_RING_JUNC_TICKS &&
        cnt > 0 && cnt < LC_BLACK_BAND_MIN)
    {
        s_junc_cnt = 0;

        if (!s_ring_mode)
        {
#if LC_RING_ENTER_ENABLE
            /* 进环：方向先按默认值试，转完看有没有压到线再决定要不要反向 */
            s_ring_mode       = 1;
            s_ring_edges      = 0;
            s_ring_enter_tick = now;
            s_ring_dir        = LC_RING_DIR_FIRST;
            s_ring_turn       = 1;
            s_ring_turn_tick  = now;
            s_was_white       = 0;
#if LC_RING_LOG
            printf("RING ENTER dir=%d\r\n", s_ring_dir);
#endif
#endif
        }
        else if (s_ring_edges >= LC_RING_MIN_EDGES)
        {
            /* 绕回来又碰到接点，而且已经过了足够多的角 -> 出环 */
            s_ring_mode      = 0;
            s_ring_exit_tick = now;
#if LC_RING_LOG
            printf("RING EXIT edges=%d\r\n", s_ring_edges);
#endif
        }
    }
    else
    {
        s_junc_cnt = 0;
    }

    return 0;
}

/* SysTick 每 1ms 调一次，10 分频。返回 1 表示本次是控制节拍，
 * 由 SysTick_Handler 立刻执行控制，不再等主循环。 */
uint8_t Line_TickIsr(void)
{
    static uint8_t div = 0;

    if (++div >= LINE_TICK_DIV)
    {
        div = 0;
        return 1;
    }
    return 0;
}

void Line_ControlReset(uint32_t now)
{
    s_state      = LC_NORMAL;
    s_state_tick = now;
    s_start_tick = now;
    s_black_tick = 0;
    s_saw_black  = 0;
    s_err        = 0;
    s_last_err   = 0;
    s_dir        = 1;
    s_white_cnt  = 0;
    s_white_tick = 0;
    s_white_cause = WC_START;
    s_last_cnt   = 0;
    s_last_steer = 0;
    s_steer_prev = 0;
    s_e_lpf_x16  = 0;
    s_e_prev     = 0;
    s_lpf_init   = 0;
    s_int_x10    = 0;
    s_black_ignore = 0;
    s_limit        = 0;
    s_limit_tick   = 0;
    s_limit_sign   = 0;
    s_last_abs_e   = 0;
    s_limit_cnt    = 0;
    /* 环岛：全部清零。带上一轮的残值会让"按 4 停车再按 1 发车"直接冲下赛道 */
    s_ring_mode       = 0;
    s_ring_edges      = 0;
    s_ring_enter_tick = 0;
    s_ring_exit_tick  = 0;
    s_ring_dir        = 0;
    s_ring_turn       = 0;
    s_ring_turn_tick  = 0;
    s_junc_cnt        = 0;
    s_was_white       = 0;

#if LC_RING_LOG
    s_probe_active = 0;
    s_probe_frames = 0;
    s_probe_peak   = 0;
    s_probe_e      = 0;
#endif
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

    int      i, cnt, sum, e, e_f, steer, p, d, carry, lim;
    uint32_t dt;

    *left  = 0;
    *right = 0;

#if LC_TRACE_ENABLE
    g_line_snap_p = 0;
    g_line_snap_d = 0;
#endif

    /* ---------- 兜底 1：跑够 LC_FINISH_FORCE_MS 还没停，强制判终点 ----------
     * 这一条是"绝不允许无限绕圈"的最后保证：即使终点横线一次都没检测到，
     * 到这个时刻也会停车并显示成绩，不会一直跑到电池耗尽。
     */
    if ((now - s_start_tick) >= LC_FINISH_FORCE_MS)
    {
        s_state = LC_FINISH;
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

    g_line_snap_cnt = (uint8_t)cnt;    /* 日志快照：本周期压了几路 */

    /* 只要压到线，就清掉丢线消抖计数和全白计时 */
    if (cnt > 0)
    {
        s_white_cnt  = 0;
        s_white_tick = 0;
        s_last_cnt   = (uint8_t)cnt;   /* 记住最后一次有线的路数，供成因判定 */
    }
#if LC_RING_LOG
    {
        int ee = (cnt > 0) ? (sum * 10) / cnt : 0;

        if (cnt>=3)
        {
            if (!s_probe_active)
            {
                s_probe_active = 1;
                s_probe_frames = 0;
                s_probe_peak = 0;
                s_probe_e = 0;
            }
            if (s_probe_frames < 255) s_probe_frames++;
            if (cnt > s_probe_peak)   s_probe_peak = (int8_t)cnt;
            if (ee > s_probe_e)       s_probe_e = ee;
            if (-ee > s_probe_e)      s_probe_e = -ee;
        }
        else if (s_probe_active)
        {
            s_probe_active = 0;
            printf("JUNC f=%d peak=%d e=%d end=%s\r\n",
            s_probe_frames, s_probe_peak, s_probe_e,
            (cnt ==0) ? "WHITE" : "LINE");
        }
    }
#endif
#if LC_RING_ENABLE
    /* 环岛状态机放在黑带判断之前：它需要同时看到 cnt==0（数边）和 cnt>0（接点）。
     * 返回 1 表示它已经接管左右轮（进环转向 / 出环屏蔽），直接返回。 */
    if (Line_RingStep(now, cnt, left, right))
    {
        s_state = LC_NORMAL;
        return s_state;
    }
#endif
    /* ================= 1. 黑带：十字 / 起跑线 / 终点线 =================
     * 判据从"全白"改到"黑带持续时间"：
     *   十字      = 两条线交叉，5 路全黑时长 ≈ 线厚 18mm / 车速
     *   起跑/终点 = 同样是 18mm 厚的横线，传感器上**和十字完全同构**
     * 所以"宽横线"不能用来区分终点和十字：0.4~0.5m/s 时两者都只有 30~45ms，
     * 还受压线角度影响（斜着过更长）。时间本来就只能区分"跑了多久"：
     *   黑带持续 >= LC_CROSS_MIN_MS（必须按实测标定，约 0.7×实测时长）
     *   再叠加"发车 3s 内不算（那是起跑线）"和"跑够 LC_FINISH_MIN_MS"两道门限。
     * 注意 LC_FINISH_MIN_MS 之后到终点之间不能还有十字，否则会在十字处误停。
     */
    if (cnt >= LC_BLACK_BAND_MIN)
    {
        s_saw_black = now;      /* 记下"最近一次看到全黑"的时刻，供全白成因判定 */

        if (s_black_tick == 0)                    /* 黑带上升沿 */
        {
            s_black_tick   = now;
            s_black_ignore = ((now - s_start_tick) < LC_START_IGNORE_MS) ? 1U : 0U;
        }

        if (!s_black_ignore &&
            (now - s_black_tick) >= LC_CROSS_MIN_MS &&
            (now - s_start_tick) >= LC_FINISH_MIN_MS)
        {
            s_state = LC_FINISH;                  /* 宽横线 + 跑够时间 = 终点 */
            return s_state;
        }

        /* 其余一律当十字：直行通过，等传感器自己退出，不定时 */
        s_state   = LC_NORMAL;
        s_lpf_init = 0;               /* 清微分状态，出十字时不要甩一下 */
        s_int_x10 = 0;                /* 清积分：横线不是弯道，别把直行偏差记成弯道补偿 */
        *left     = Line_BaseSpeed();
        *right    = Line_BaseSpeed();
        return s_state;
    }
#if LC_BLACK_LOG
    /* 黑带下降沿：记下"固件看到的"持续时长，用来标定 LC_CROSS_MIN_MS。
     * 这里在中断里，绝不能 printf —— 只置标志，由主循环打印。 */
    if (s_black_tick != 0)
    {
        g_line_black_ms  = Line_ControlBlackMs(now);
        g_line_black_evt = 1;
    }
#endif
    s_black_tick = 0;

    /* ================= 2. 全白：先判成因，再分发 =================
     * 同样是 5 路全白，三种成因的正确动作完全相反：
     *   折角（线从边缘溜走）  -> 内轮停 + 外轮快，前进式急转追过去
     *   直角（刚撞过一条横线）-> 先直行越过线宽，再原地长扫
     *   断路（直线进入缺口）  -> 保持方向直行跨过去
     * 以前三条共用一个时间窗，所以只能顾一头，折角永远过不去。
     */
    if (cnt == 0)
    {
        /* 看不到线：微分状态归零，重新压回线时不要甩一下方向 */
        s_lpf_init = 0;
        s_int_x10  = 0;              /* 全白期间无方位信息，积分清零防误累积 */

        if (s_white_tick == 0)
        {
            s_white_tick  = now;
            s_white_cause = Line_WhiteCause(now);   /* 只判一次，之后不再改判 */
        }
        dt = now - s_white_tick;

        /* 发车窗口过了但成因还停在 START：补判一次，
         * 否则发车那一秒判下的 START 会让车一直直行下去。 */
        if (s_white_cause == WC_START &&
            (now - s_start_tick) >= LC_START_SEARCH_MS)
            s_white_cause = Line_WhiteCause(now);

        switch (s_white_cause)
        {
        case WC_START:
            /* 还没压上起跑线：直行找线，不要乱转 */
            s_white_cnt = 0;
            s_state     = LC_NORMAL;
            *left       = Line_BaseSpeed();
            *right      = Line_BaseSpeed();
            return s_state;

        case WC_CORNER:
            /* 直角 / T 型：先直行 LC_CORNER_DELAY_MS 越过线宽，
             * 然后落到下面的扫角 —— 直角必须靠原地转才能找到新方向的边。 */
            if (dt < Line_ScaleMs(LC_CORNER_DELAY_MS))
            {
                s_white_cnt = 0;
                s_state     = LC_NORMAL;
                *left       = Line_BaseSpeed();
                *right      = Line_BaseSpeed();
                return s_state;
            }
            break;

        case WC_EDGE:
            /* 折角：线是被"拽"走的，往前切一个小半径圆弧就能追上。
             * 内轮反转（LC_EDGE_INNER < 0）提供反向力矩。原来设 0（停转当支点）
             * 只在低速成立；12V 下车速近 1m/s，停转的内轮会被地面拖着前滑，
             * 变成横向拖拽而不是绕支点旋转 —— 表现就是"车头偏一点就滑出赛道"。 */
            if (dt < LC_EDGE_TURN_MS)
            {
                s_white_cnt = 0;
                s_state     = LC_NORMAL;
                if (s_last_err >= 0) { *left = LC_EDGE_OUTER; *right = LC_EDGE_INNER; }
                else                 { *left = LC_EDGE_INNER; *right = LC_EDGE_OUTER; }
                return s_state;
            }
            break;

        case WC_GAP:
        default:
            /* 断路：直线进入的，保持方向跨过去。
             * 时间按速度缩放 —— 这里衡量的是距离，不是时间。 */
            if (dt < Line_ScaleMs(LC_GAP_MS))
            {
                s_white_cnt = 0;
                s_state     = LC_NORMAL;
                carry = s_last_steer / 2;
                if (carry >  LC_GAP_STEER_MAX) carry =  LC_GAP_STEER_MAX;
                if (carry < -LC_GAP_STEER_MAX) carry = -LC_GAP_STEER_MAX;
                *left  = Line_BaseSpeed() + carry;
                *right = Line_BaseSpeed() - carry;
                return s_state;
            }
            break;
        }

        /* ---------- 统一落到"扫角"：单向长扫 -> 反向长扫 ---------- */
        if (s_white_cnt < 255) s_white_cnt++;
        if (s_white_cnt < LC_LOST_DEBOUNCE)
        {
            /* 消抖：可能只是瞬时漏检，保持原偏转继续走。
             * 这里和上面各分支共用同一个 carry 限幅，避免越过判据那一刻
             * 转向量从 ±8 突然跳到 ±32（原来就是一次 4 倍突变）。 */
            s_state = LC_NORMAL;
            carry   = s_last_steer / 2;
            if (carry >  LC_GAP_STEER_MAX) carry =  LC_GAP_STEER_MAX;
            if (carry < -LC_GAP_STEER_MAX) carry = -LC_GAP_STEER_MAX;
            *left  = Line_BaseSpeed() + carry;
            *right = Line_BaseSpeed() - carry;
            return s_state;
        }

        /* 确认丢线：记住线最后出现在车的哪一侧，作为第一扫描方向 */
        if (s_state != LC_LOST)
        {
            s_state      = LC_LOST;
            s_state_tick = now;
            s_dir        = (s_last_err >= 0) ? 1 : -1;
        }

        dt = now - s_state_tick;

        if (dt >= (LC_SCAN_MS * 2))
        {
            s_state = LC_GIVEUP;       /* 两段共约 560° 都没扫到，才放弃 */
            return s_state;
        }

        /* 第一段朝 s_dir 扫，第二段反向。每段约 280°，
         * 无论拐角朝哪个方向都必然扫到 —— 这是直角唯一能过的原因。 */
        if (dt < LC_SCAN_MS)
        {
            if (s_dir > 0) { *left = LC_SCAN_OUTER; *right = LC_SCAN_INNER; }
            else           { *left = LC_SCAN_INNER; *right = LC_SCAN_OUTER; }
        }
        else
        {
            if (s_dir > 0) { *left = LC_SCAN_INNER; *right = LC_SCAN_OUTER; }
            else           { *left = LC_SCAN_OUTER; *right = LC_SCAN_INNER; }
        }
        s_state = LC_LOST;
        return s_state;
    }

    /* ================= 3. 正常压线：折向 / PID ================= */
    s_state      = LC_NORMAL;
    s_state_tick = now;
    s_white_cnt  = 0;

    /* 偏差 x10：-20(最左) ~ 0(居中) ~ +20(最右) */
    e          = (sum * 10) / cnt;
    s_err      = e;
    s_last_err = e;
    g_line_snap_e = (int16_t)e;        /* 日志快照 */

    {
        int ae = (e < 0) ? -e : e;
        s_last_abs_e = ae;

#if LC_LIMIT_ENABLE
        /* ---------- 极限转向：直角 / 折线 / 六边形尖角 ----------
         * 进入：|e| 达到 20，说明线已经贴到视场最边缘，PID 那点差速
         *       最多画出 ~56mm 的圆弧，已经跟不上，再修就会切到线外。
         * 退出：|e| 回到 10 以内（滞后，避免 15/20 之间来回跳变成抖动）。
         *
         * 为什么不会在普通弯道误触发：仿真里 R150 的急弯稳态偏差只有 5mm，
         * R90 也只有 15mm 以内，|e| 到不了 20。
         */
        if (s_limit)
        {
            /* 退出：偏差回到 10 以内；符号翻了（转过头了）；或者兜底超时。
             * 符号必须判 —— 转过头时 |e| 仍然是 20，只看绝对值会一直朝
             * 原方向转下去，直接甩出地图。超时是最后一道保险。
             * 还必须过 LC_LIMIT_MIN_MS 最小保持时间：刚进入时车还没转过去，
             * |e| 一定还是 20，不设下限就会"进去立刻退出"，变成抖动源。
             */
            if ((now - s_limit_tick) >= LC_LIMIT_MIN_MS &&
                (ae <= LC_LIMIT_EXIT ||
                 ((e > 0) != (s_limit_sign > 0)) ||
                 (now - s_limit_tick) >= LC_LIMIT_HOLD_MS))
                s_limit = 0;
        }
        else if (ae >= LC_LIMIT_ENTER && cnt == 1)
        {
            /* 必须连续 LC_LIMIT_DEBOUNCE 个节拍都满足才进入。
             * 单帧满足就进 = 把传感器的一次单点跳变当成"遇到尖角"。 */
            if (++s_limit_cnt >= LC_LIMIT_DEBOUNCE)
            {
                s_limit      = 1;
                s_limit_tick = now;
                s_limit_sign = e;
                s_limit_cnt  = 0;
            }
        }
        else
        {
            s_limit_cnt = 0;      /* 条件一断就重新计数，不接受断续累加 */
        }

        if (s_limit)
        {
            s_state    = LC_NORMAL;
            s_lpf_init = 0;                /* 极限转向期间不走 PID，清掉记忆 */
            s_int_x10  = 0;
            if (e > 0) { *left = LC_LIMIT_OUTER; *right = LC_LIMIT_INNER; }  /* 线在右 -> 向右折 */
            else       { *left = LC_LIMIT_INNER; *right = LC_LIMIT_OUTER; }  /* 线在左 -> 向左折 */
            return s_state;
        }
#endif
    }

    /* ---------- 偏差低通：只服务 D，不再动 P ----------
     * e 只有 0/±5/±10/±15/±20 五档，而车的位置是连续的。
     * 台阶直接求导，D 会把"量化跳变"当成"车在横移"：
     * e 跳一档 de=5，乘上 KD 就是一个持续几十毫秒的假脉冲。
     * 所以 D 必须用平滑值 —— 但只给 D。
     *
     * P 不能用这个值：定点 /4 每拍丢余数，稳定后停在
     * 79/16=4、159/16=9（恒定偏低 1 档），再叠加死区和整数除法，
     * 0->5 跳变后 P 前 50ms 输出 0、60ms 才 1。
     * 0.4m/s 下 50ms 就是 20mm，接近半个视场（±25mm）——
     * "识别到了，等 P 反应过来线已经出去了"就是这个真空期。
     * 所以：P/I 用原始 e，只有 D 用 e_f。
     */
    if (!s_lpf_init)
    {
        s_e_lpf_x16 = (int32_t)e * 16;   /* 重新压线后从当前值起步，避免首拍冲击 */
        s_e_prev    = e;
        s_lpf_init  = 1;
    }
    s_e_lpf_x16 += ((int32_t)e * 16 - s_e_lpf_x16) / LC_E_FILT_DIV;
    e_f = (int)(s_e_lpf_x16 / 16);       /* 只给 D 用；e 保持原始值 */

    /* ---------- P：用原始 e ----------
     * 就是为了去掉那 40~60ms 的真空期（0->5 时滤波 P 输出还是 0）。
     * e=5 给 2，e=10 给 7（base=30 下刚好够 R300），e=20 给约 24。
     * 弯道切外/转不够再动 KP，不要先降 WHEEL_MIN。
     */
    {
        int ae = (e < 0) ? -e : e;

        if (ae > LC_ERR_DEADBAND)
        {
            p = (ae - LC_ERR_DEADBAND) * LC_KP / 10;
            if (ae > LC_KP_KNEE)
                p += (ae - LC_KP_KNEE) * LC_KP_HI / 10;
            if (e < 0) p = -p;
        }
        else
        {
            p = 0;
        }
    }

    /* ---------- D：只对"滤波后的 e_f"做差分 ----------
     * 差分对象必须是 e_f，不能是原始台阶值：原始 e 跳一档 de=5，
     * 乘上 KD 就是一个顶满限幅的假脉冲（旧版"长时基微分"就栽在这）。
     * de 是"每 10ms 变化多少（x10 单位）"：de=1 给 6。
     * 滤波值恒定偏低 1 档，但 D 只取差分，恒定偏置自己抵消。
     */
    d = (e_f - s_e_prev) * LC_KD;
    s_e_prev = e_f;
    if (d >  LC_D_OUT_MAX) d =  LC_D_OUT_MAX;
    if (d < -LC_D_OUT_MAX) d = -LC_D_OUT_MAX;

#if LC_TRACE_ENABLE
    g_line_snap_p = (int8_t)p;
    g_line_snap_d = (int8_t)d;
#endif

    /* ---------- I：积分分离 + 抗饱和 ----------
     * 定半径弯道上，纯 P 必须靠"一直偏一点"才能维持转向，车会稳定贴在外沿。
     * 积分项把这个恒定偏差慢慢补掉，车才能真的压着线走。
     *   1) 死区内不积分（那是传感器量化噪声，累起来会让车自己漂）
     *   2) |偏差| 太大时先不积分（等 P 把车拉回来，避免积分饱和）
     *   3) 累加器限幅在 ±LC_INT_MAX，超了就夹住
     */
    if (e > LC_ERR_DEADBAND || e < -LC_ERR_DEADBAND)
    {
        if (e <= LC_INT_ERR_MAX && e >= -LC_INT_ERR_MAX)
            s_int_x10 += e * LC_KI;

        if (s_int_x10 >  LC_INT_MAX * 10) s_int_x10 =  LC_INT_MAX * 10;
        if (s_int_x10 < -LC_INT_MAX * 10) s_int_x10 = -LC_INT_MAX * 10;
    }

    /* ---------- 合成：P + I + D ---------- */
    steer  = p + s_int_x10 / 10 + d;

    /* ---------- 输出斜率限制 ----------
     * P 用的是原始 e，5 档台阶在 P 上只差约 5，通常小于 LC_STEER_SLEW，
     * 挡不住量化跳变；这一层主要吃掉"全白/十字回到线上"那一拍的突变。
     * 每拍最多变化 LC_STEER_SLEW，0 -> 24 约 40ms（16mm）。
     * 直道出现 <0.3s 的小抖时，先降它（6->4），不要先动 KD。
     * 只作用于正常循迹；直角/折角/扫角直接写左右轮，不经过这里。 */
    if (steer > s_steer_prev + LC_STEER_SLEW) steer = s_steer_prev + LC_STEER_SLEW;
    if (steer < s_steer_prev - LC_STEER_SLEW) steer = s_steer_prev - LC_STEER_SLEW;

    if (steer >  LC_STEER_MAX) steer =  LC_STEER_MAX;
    if (steer < -LC_STEER_MAX) steer = -LC_STEER_MAX;

    /* 再按当前基础速度钳一次：必须保证内轮还剩 LC_WHEEL_MIN 的余量。
     * 否则 base=40、steer=40 时内轮直接算出 0，Motor_Set 会执行短接刹车，
     * 车就变成"走一下停一下"——这是现场表现为"抖"的另一个来源。
     * 这样转向能力会随基础速度自动收敛，低速时也不会把内轮甩成负值。 */
    lim = Line_BaseSpeed() - LC_WHEEL_MIN;
    if (lim < 0) lim = 0;
    if (steer >  lim) steer =  lim;
    if (steer < -lim) steer = -lim;

    /* 差速：偏右 -> 左轮快、右轮慢；偏左相反。两轮都不反转 */
    s_last_steer = steer;            /* 记住它，丢线消抖期间接着用 */
    s_steer_prev = steer;            /* 斜率限制基准：记录限幅后的最终值 */
    *left  = Line_BaseSpeed() + steer;
    *right = Line_BaseSpeed() - steer;

    if (*left  > MOTOR_SPEED_MAX) *left  = MOTOR_SPEED_MAX;
    if (*right > MOTOR_SPEED_MAX) *right = MOTOR_SPEED_MAX;
    if (*left  < 0)               *left  = 0;
    if (*right < 0)               *right = 0;

    return s_state;
}

/* ================= 对外查询：巡线实际速度 ================= */
int Line_RunSpeed(void)
{
    return Line_BaseSpeed();
}
