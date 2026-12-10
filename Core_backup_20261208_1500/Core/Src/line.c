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
 * 控制快照（中断写、主循环读，只用于日志和 OLED，不参与控制）
 * ================================================================== */
volatile int16_t  g_line_snap_e     = 0;
volatile int16_t  g_line_snap_steer = 0;
volatile uint8_t  g_line_snap_cnt   = 0;
volatile uint8_t  g_line_snap_state = 0;
volatile uint8_t  g_line_black_evt  = 0;
volatile uint32_t g_line_black_ms   = 0;
volatile int16_t  g_line_snap_v     = 0;
volatile int16_t  g_line_snap_vel   = 0;
volatile uint32_t g_line_snap_odo   = 0;
volatile uint8_t  g_line_snap_elem  = 0;

#if LC_TRACE_ENABLE
LC_TraceRec_t     g_trace_buf[LC_TRACE_LEN];
volatile uint32_t g_trace_total = 0;
volatile int8_t   g_line_snap_p = 0;
volatile int8_t   g_line_snap_d = 0;
#endif

/* ==================================================================
 * 内部状态
 * ================================================================== */

/* 元素状态：同一时刻只有一个生效 */
enum
{
    EL_NORMAL = 0,   /* 正常循迹                                   */
    EL_START,        /* 发车窗口内全白：直行找线                    */
    EL_CROSS,        /* 横线 / 十字：保持方向直行通过               */
    EL_GAP,          /* 断路：保持方向直行跨过                      */
    EL_CORNER_ADV,   /* 直角：先直行到拐角（传感器前置距离）        */
    EL_EDGE,         /* 折角：内轮反转急转追线                      */
    EL_SCAN,         /* 兜底扫角（两个方向各试一次）                */
    EL_RING_TURN,    /* 圆环：强制转向进环                          */
    EL_RING_TRACK,   /* 圆环：绕环循迹                              */
    EL_RING_EXIT     /* 圆环：出环后屏蔽分叉                        */
};

/* 全白成因（进入全白那一拍判一次，之后整段沿用） */
enum
{
    WC_START = 0,    /* 发车窗口内，还没压上线       */
    WC_CORNER,       /* 刚压过一条横线又全白 = 直角  */
    WC_EDGE,         /* 线从视场边缘溜走 = 折角      */
    WC_GAP,          /* 直线进入缺口 = 断路          */
    WC_SCAN          /* 其它，兜底扫角               */
};

static LC_State_t s_state;          /* 对外状态（LC_xxx）                  */
static uint8_t    s_elem;           /* 当前元素状态（EL_xxx）              */
static uint32_t   s_elem_tick;      /* 进入当前元素状态的时刻              */
static uint32_t   s_elem_odo;       /* 进入当前元素状态时的里程            */

static uint32_t   s_start_tick;     /* 发车时刻                            */
static uint32_t   s_odo_c;          /* 累计里程 x0.01mm                    */
static int        s_v_out;          /* 当前下发的基础速度                  */
static int        s_v_cap;          /* 速度上限（菜单值夹到 LC_SPEED_CAP） */

/* α-β 位置估计器 */
static int32_t    s_pos_x16;        /* 位置（档位 x10，再 x16 定点）       */
static int32_t    s_vel_x16;        /* 横向速度（档位 x10 / 拍，x16 定点） */
static uint8_t    s_est_init;       /* 估计器是否已初始化                  */

/* 传感器历史 */
static int        s_e_raw;          /* 本拍原始偏差                        */
static int        s_last_e;         /* 最后一次压到线时的偏差              */
static uint8_t    s_last_cnt;       /* 最后一次压到线时的路数              */
static uint32_t   s_white_tick;     /* 全白起始时刻，0 = 当前不是全白      */
static uint32_t   s_white_odo;      /* 全白起始时的里程                    */
static uint8_t    s_white_cause;    /* 本次全白的成因                      */
static uint16_t   s_straight_ticks; /* 连续 |e|<=LC_GAP_MAX_E 的拍数，
                                     * 判断路用：全白前必须是直线进来的    */

/* 直道段 steer 统计：标定 LC_TRIM_X10 用 */
static int32_t    s_str_sum;        /* 直道段 steer 累加                   */
static uint32_t   s_str_cnt;        /* 直道段样本数                        */

/* 横线（十字 / 起跑线 / 终点线） */
static uint32_t   s_band_tick;      /* 横线起始时刻，0 = 当前不在横线上    */
static uint32_t   s_band_end_tick;  /* 最近一次横线结束的时刻，0 = 没见过  */
static uint8_t    s_band_ignore;    /* 1 = 这条横线是起跑线，不算终点      */

/* 转向 */
static int        s_steer_prev;     /* 上一拍实际输出的转向量（斜率基准）  */
static int        s_last_steer;     /* 最近一次正常循迹的转向量            */

/* 扫角 */
static int8_t     s_dir;            /* 当前转向方向：+1 右 / -1 左          */
static uint8_t    s_tries;          /* 已试过的方向数                      */

/* 圆环 */
static uint8_t    s_ring_mode;      /* 1 = 正在绕环                        */
static uint8_t    s_ring_edges;     /* 已转过的弯数                        */
static uint8_t    s_ring_tried;     /* 进环方向已试错次数                  */
static uint8_t    s_junc_ticks;     /* 分叉候选已持续的拍数                */
static uint32_t   s_ring_odo;       /* 进环时的里程                        */
static uint32_t   s_ring_mask_odo;  /* 出环后屏蔽分叉的截止里程            */

/* ==================================================================
 * 小工具
 * ================================================================== */

/* 巡线速度上限：把菜单值夹到 [LC_SPEED_MIN, LC_SPEED_CAP]。
 * 这样即使 Flash 里存着 60、70，巡线也只用到上限，
 * 不会因为"上次调快了"导致这次过弯切角脱线。 */
static int Line_SpeedCap(void)
{
    int v = (int)g_car_speed;

    if (v > LC_SPEED_CAP) v = LC_SPEED_CAP;
    if (v < LC_SPEED_MIN) v = LC_SPEED_MIN;
    return v;
}

static int Line_Abs(int v)
{
    return (v < 0) ? -v : v;
}

static void Line_SetElem(uint8_t elem, uint32_t now)
{
    s_elem      = elem;
    s_elem_tick = now;
    s_elem_odo  = s_odo_c;
}

/* 直接下发左右轮（元素状态用，不经过差速与斜率限制） */
static void Line_Drive(int left, int right, int *out_l, int *out_r)
{
    if (left  > MOTOR_SPEED_MAX) left  = MOTOR_SPEED_MAX;
    if (right > MOTOR_SPEED_MAX) right = MOTOR_SPEED_MAX;
    *out_l = left;
    *out_r = right;
}

/* ==================================================================
 * 第 2 层：α-β 位置估计
 *   pred  = pos + vel
 *   resid = e_raw - pred
 *   pos  += ALPHA * resid
 *   vel  += BETA  * resid
 * 作用：把 0/±5/±10/±15/±20 五档台阶抹成连续量，并给出横向速度。
 * ================================================================== */
static void Est_Reset(int e)
{
    s_pos_x16  = (int32_t)e * 16;
    s_vel_x16  = 0;
    s_est_init = 1;
}

static void Est_Update(int e_raw, int *e_pred, int *vel)
{
    int32_t pred, resid, lead;

    if (!s_est_init)
    {
        Est_Reset(e_raw);
    }

    pred  = s_pos_x16 + s_vel_x16;
    resid = (int32_t)e_raw * 16 - pred;

    s_pos_x16 = pred + resid * LC_AB_ALPHA_X10 / 10;
    s_vel_x16 = s_vel_x16 + resid * LC_AB_BETA_X10 / 10;

    /* 夹幅：估计器不许跑到视场外去 */
    if (s_pos_x16 >  (int32_t)LC_E_CLAMP * 16) s_pos_x16 =  (int32_t)LC_E_CLAMP * 16;
    if (s_pos_x16 < -(int32_t)LC_E_CLAMP * 16) s_pos_x16 = -(int32_t)LC_E_CLAMP * 16;
    if (s_vel_x16 >  (int32_t)LC_VEL_CLAMP * 16) s_vel_x16 =  (int32_t)LC_VEL_CLAMP * 16;
    if (s_vel_x16 < -(int32_t)LC_VEL_CLAMP * 16) s_vel_x16 = -(int32_t)LC_VEL_CLAMP * 16;

    /* 提前量：用横向速度外推 LC_LEAD_TICKS 拍之后的位置 */
    lead = s_pos_x16 + s_vel_x16 * LC_LEAD_TICKS;

    if (lead >  (int32_t)LC_E_CLAMP * 16) lead =  (int32_t)LC_E_CLAMP * 16;
    if (lead < -(int32_t)LC_E_CLAMP * 16) lead = -(int32_t)LC_E_CLAMP * 16;

    *e_pred = (int)(lead / 16);
    *vel    = (int)(s_vel_x16 / 16);
}

/* ==================================================================
 * 第 4 层：转向量
 *   P 用预测位置 e_pred（连续量 + 提前量）
 *   D 直接用估计出来的横向速度，不再对台阶做差分
 * ================================================================== */
static int Line_Steer(int e_pred, int *p_out, int *d_out)
{
    int ae = Line_Abs(e_pred);
    int p  = ae * LC_KP / 10;
    int d  = (int)(s_vel_x16 * LC_KD / 16);

    if (ae > LC_KP_KNEE)
    {
        p += (ae - LC_KP_KNEE) * LC_KP_HI / 10;
    }
    if (e_pred < 0)
    {
        p = -p;
    }

    if (d >  LC_D_OUT_MAX) d =  LC_D_OUT_MAX;
    if (d < -LC_D_OUT_MAX) d = -LC_D_OUT_MAX;

    *p_out = p;
    *d_out = d;

    return p + d;
}

/* ==================================================================
 * 第 5 层：速度规划
 *   偏差大 / 横移快 -> 降速；直道 -> 回到上限。
 *   减速比加速快：进弯要立刻慢下来，出弯可以慢慢提上去。
 * ================================================================== */
static int Line_PlanSpeed(int e_pred, int vel)
{
    int target = s_v_cap;
    int ae     = Line_Abs(e_pred);
    int av     = Line_Abs(vel);

    target -= ae * LC_V_E_GAIN / 10;
    target -= av * LC_V_VEL_GAIN;

    if (target < LC_SPEED_MIN) target = LC_SPEED_MIN;
    if (target > s_v_cap)      target = s_v_cap;

    if (s_v_out < target)
    {
        s_v_out += LC_V_ACCEL;
        if (s_v_out > target) s_v_out = target;
    }
    else if (s_v_out > target)
    {
        s_v_out -= LC_V_DECEL;
        if (s_v_out < target) s_v_out = target;
    }

    if (s_v_out < LC_SPEED_MIN) s_v_out = LC_SPEED_MIN;

    return s_v_out;
}

/* ==================================================================
 * 全白成因判定：只看进入全白那一刻的状态
 * ================================================================== */
static uint8_t Line_WhiteCause(uint32_t now)
{
    if ((now - s_start_tick) < LC_START_SEARCH_MS)
    {
        return WC_START;
    }

    /* 刚压过一条横线又全白 = 直角。
     * 要求压线时 |e| 小：正对拐角才会这样；
     * 斜着压过去的折角 |e| 已经在 15 上下，交给 WC_EDGE。 */
    if (s_band_end_tick != 0 &&
        (now - s_band_end_tick) <= LC_CORNER_SEEN_MS &&
        Line_Abs(s_last_e) <= LC_CORNER_MAX_E)
    {
        return WC_CORNER;
    }

    /* 线从视场边缘溜走 = 折角 */
    if (Line_Abs(s_last_e) >= LC_EDGE_ENTER_E)
    {
        return WC_EDGE;
    }

    /* 直线进入缺口 = 断路。
     * 必须"进入全白前已经连续直线了 LC_GAP_STRAIGHT_TICKS 拍"，
     * 否则弯道入口会被误判成断路，车直行 220mm 冲出赛道。 */
    if (Line_Abs(s_last_e) <= LC_GAP_MAX_E &&
        s_straight_ticks >= LC_GAP_STRAIGHT_TICKS)
    {
        return WC_GAP;
    }

    return WC_SCAN;
}

/* ==================================================================
 * 圆环分叉检测
 *   两条线在分叉点夹角很小，阵列会同时压到 3~4 路且偏差接近 0。
 *   十字是 5 路全黑，被 LC_RING_JUNC_MAX_CNT 挡在外面。
 * ================================================================== */
static uint8_t Line_RingJunction(int cnt, int e_raw)
{
    if (cnt >= LC_RING_JUNC_MIN_CNT &&
        cnt <= LC_RING_JUNC_MAX_CNT &&
        Line_Abs(e_raw) <= LC_RING_JUNC_MAX_E)
    {
        if (++s_junc_ticks >= LC_RING_JUNC_TICKS)
        {
            s_junc_ticks = 0;
            return 1;
        }
    }
    else
    {
        s_junc_ticks = 0;
    }

    return 0;
}

/* ==================================================================
 * 10ms 分频：SysTick 1ms 调一次，返回 1 表示本拍该跑控制
 * ================================================================== */
static uint8_t s_tick_div = 0;

uint8_t Line_TickIsr(void)
{
    if (++s_tick_div >= LINE_TICK_DIV)
    {
        s_tick_div = 0;
        return 1;
    }
    return 0;
}

/* ==================================================================
 * 复位：发车前调用，清掉上一圈的所有状态
 * ================================================================== */
void Line_ControlReset(uint32_t now)
{
    s_state         = LC_NORMAL;
    s_elem          = EL_NORMAL;
    s_elem_tick     = now;
    s_elem_odo      = 0;
    s_start_tick    = now;
    s_odo_c         = 0;
    s_v_cap         = Line_SpeedCap();
    s_v_out         = s_v_cap;

    s_pos_x16       = 0;
    s_vel_x16       = 0;
    s_est_init      = 0;

    s_e_raw         = 0;
    s_last_e        = 0;
    s_last_cnt      = 0;
    s_white_tick    = 0;
    s_white_odo     = 0;
    s_white_cause   = WC_SCAN;
    s_straight_ticks = 0;
    s_str_sum       = 0;
    s_str_cnt       = 0;

    s_band_tick     = 0;
    s_band_end_tick = 0;
    s_band_ignore   = 0;

    s_steer_prev    = 0;
    s_last_steer    = 0;

    s_dir           = (int8_t)LC_RING_DIR_FIRST;
    s_tries         = 0;

    s_ring_mode     = 0;
    s_ring_edges    = 0;
    s_ring_tried    = 0;
    s_junc_ticks    = 0;
    s_ring_odo      = 0;
    s_ring_mask_odo = 0;

    g_line_snap_e     = 0;
    g_line_snap_steer = 0;
    g_line_snap_cnt   = 0;
    g_line_snap_state = 0;
    g_line_black_evt  = 0;
    g_line_black_ms   = 0;
    g_line_snap_v     = (int16_t)s_v_out;
    g_line_snap_vel   = 0;
    g_line_snap_odo   = 0;
    g_line_snap_elem  = 0;
}

/* ==================================================================
 * 主控制步：10ms 一次
 * ================================================================== */
LC_State_t Line_ControlStep(const char *s, uint32_t now, int *left, int *right)
{
    /* 左 -> 右 的权重：最左 -2，中间 0，最右 +2 */
    static const int8_t w[LINE_SENSOR_NUM] = { -2, -1, 0, 1, 2 };

    int      i, cnt, sum, e_raw, e_pred, vel, steer, p, d, v, lim;

    *left  = 0;
    *right = 0;

#if LC_TRACE_ENABLE
    g_line_snap_p = 0;
    g_line_snap_d = 0;
#endif

    /* ---------- 第 1 层：采样统计 ---------- */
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
    e_raw = (cnt > 0) ? (sum * 10) / cnt : 0;
    s_e_raw = e_raw;
    g_line_snap_cnt = (uint8_t)cnt;

    /* ---------- 虚拟里程计：按上一拍实际下发的速度累加 ---------- */
    if (s_v_out > 0)
    {
        s_odo_c += (uint32_t)s_v_out * LC_ODO_PER_SPEED / 10;
    }
    g_line_snap_odo = s_odo_c;

    /* ---------- 兜底：跑够时间一定停，绝不允许无限绕圈 ---------- */
    if ((now - s_start_tick) >= LC_FINISH_FORCE_MS)
    {
        s_state = LC_FINISH;
        return s_state;
    }

    /* ---------- 横线结束（下降沿）---------- */
    if (s_band_tick != 0 && cnt < LC_BAND_MIN_CNT)
    {
        g_line_black_evt = 1;
        g_line_black_ms  = now - s_band_tick;
        s_band_end_tick  = now;
        s_band_tick      = 0;
    }

    /* ---------- 压到线 / 全白 的历史维护 ---------- */
    if (cnt == 0)
    {
        if (s_white_tick == 0)
        {
            s_white_tick  = now;
            s_white_odo   = s_odo_c;
            s_white_cause = Line_WhiteCause(now);
        }
    }
    else
    {
        s_white_tick = 0;
        s_last_e     = e_raw;
        s_last_cnt   = (uint8_t)cnt;

        /* 连续直线计数：只有一直压在正中才算"直线进来的" */
        if (Line_Abs(e_raw) <= LC_GAP_MAX_E)
        {
            if (s_straight_ticks < 1000U) s_straight_ticks++;
        }
        else
        {
            s_straight_ticks = 0;
        }
    }

    /* ================= 横线：十字 / 起跑线 / 终点线 ================= */
    if (cnt >= LC_BAND_MIN_CNT)
    {
        if (s_band_tick == 0)
        {
            s_band_tick   = now;
            s_band_ignore = ((now - s_start_tick) < LC_START_IGNORE_MS) ? 1U : 0U;
        }

        if (!s_band_ignore &&
            (now - s_band_tick) >= LC_BAND_MIN_MS &&
            s_odo_c >= LC_FINISH_MIN_ODO)
        {
            s_state = LC_FINISH;          /* 横线 + 跑够里程 = 终点 */
            return s_state;
        }

        /* 其余一律当十字：保持上一拍的方向直行通过，不改估计器 */
        Line_SetElem(EL_CROSS, now);
        s_state    = LC_NORMAL;
        s_est_init = 0;                   /* 出横线时估计器重新起步 */
        Line_Drive(s_v_out + s_last_steer, s_v_out - s_last_steer, left, right);
        g_line_snap_steer = (int16_t)s_last_steer;
        g_line_snap_state = (uint8_t)s_state;
        g_line_snap_elem  = (uint8_t)s_elem;
        return s_state;
    }

    /* ================= 压到线：正常循迹 / 圆环 ================= */
    if (cnt > 0)
    {
#if LC_RING_ENABLE
        /* ---- 圆环分叉检测 ---- */
        if (s_odo_c >= s_ring_mask_odo && Line_RingJunction(cnt, e_raw))
        {
            if (!s_ring_mode && LC_RING_ENTER_ENABLE)
            {
                /* 进环：朝预设方向强制转向 */
                s_ring_mode  = 1;
                s_ring_edges = 0;
                s_ring_tried = 0;
                s_ring_odo   = s_odo_c;
                s_dir        = (int8_t)LC_RING_DIR_FIRST;
                Line_SetElem(EL_RING_TURN, now);
            }
            else if (s_ring_mode && s_ring_edges >= LC_RING_MIN_EDGES)
            {
                /* 出环：再遇分叉，直行离开并屏蔽后续分叉 */
                s_ring_mode     = 0;
                s_ring_mask_odo = s_odo_c + (uint32_t)LC_RING_EXIT_MASK_MM * 100U;
                Line_SetElem(EL_RING_EXIT, now);
            }
        }

        /* 进环总超时：无条件出环，宁可少走一段也不许死循环 */
        if (s_ring_mode && (s_odo_c - s_ring_odo) >= (uint32_t)LC_RING_TIMEOUT_MM * 100U)
        {
            s_ring_mode     = 0;
            s_ring_mask_odo = s_odo_c + (uint32_t)LC_RING_EXIT_MASK_MM * 100U;
            Line_SetElem(EL_RING_EXIT, now);
        }
#endif

        /* ---- 元素状态退出：重新压到线就回到循迹 ---- */
        if (s_elem == EL_RING_TURN)
        {
            Line_SetElem(EL_RING_TRACK, now);   /* 强制转向后压到线 = 方向对了 */
        }
        else if (s_elem != EL_NORMAL && s_elem != EL_RING_TRACK && s_elem != EL_RING_EXIT)
        {
            Line_SetElem(EL_NORMAL, now);
            s_tries = 0;
        }

        /* ---- 第 2 层：位置估计 ---- */
        Est_Update(e_raw, &e_pred, &vel);

        /* ---- 第 4 层：转向 ---- */
        steer = Line_Steer(e_pred, &p, &d);

        /* 常驻差速偏置：把"左右电机不对称"这个常值偏航挪到前馈里。
         * 放在斜率限制之前，这样它不会干扰 slew 的动态。 */
        steer += LC_TRIM_X10 / 10;

        if (steer > s_steer_prev + LC_STEER_SLEW) steer = s_steer_prev + LC_STEER_SLEW;
        if (steer < s_steer_prev - LC_STEER_SLEW) steer = s_steer_prev - LC_STEER_SLEW;
        if (steer >  LC_STEER_MAX) steer =  LC_STEER_MAX;
        if (steer < -LC_STEER_MAX) steer = -LC_STEER_MAX;

        /* ---- 第 5 层：速度 ---- */
        v = Line_PlanSpeed(e_pred, vel);

        /* 内轮余量钳位：保证内轮不落进电机死区 */
        lim = v - LC_WHEEL_MIN;
        if (lim < 0) lim = 0;
        if (steer >  lim) steer =  lim;
        if (steer < -lim) steer = -lim;

        s_steer_prev = steer;
        s_last_steer = steer;

        /* 直道统计：只统计"压在正中"的正常循迹拍，供标定 LC_TRIM_X10。
         * 统计的是最终下发的 steer（含 trim），所以正确标定后均值应接近 0。 */
        if (s_elem == EL_NORMAL && Line_Abs(e_pred) <= LC_GAP_MAX_E)
        {
            s_str_sum += steer;
            if (s_str_cnt < 100000U) s_str_cnt++;
        }

        *left  = v + steer;
        *right = v - steer;
        if (*left  > MOTOR_SPEED_MAX) *left  = MOTOR_SPEED_MAX;
        if (*right > MOTOR_SPEED_MAX) *right = MOTOR_SPEED_MAX;
        if (*left  < 0) *left  = 0;
        if (*right < 0) *right = 0;

        s_state = LC_NORMAL;

        g_line_snap_e     = (int16_t)e_pred;
        g_line_snap_steer = (int16_t)steer;
        g_line_snap_v     = (int16_t)v;
        g_line_snap_vel   = (int16_t)vel;
#if LC_TRACE_ENABLE
        g_line_snap_p = (int8_t)p;
        g_line_snap_d = (int8_t)d;
#endif
        g_line_snap_state = (uint8_t)s_state;
        g_line_snap_elem  = (uint8_t)s_elem;

        return s_state;
    }

    /* ================= 全白：按成因处理 ================= */
    {
        uint32_t white_mm = (s_odo_c - s_white_odo) / 100U;
        int      keep;

        /* 第一次进入全白：按成因选状态 */
        if (s_elem == EL_NORMAL || s_elem == EL_CROSS || s_elem == EL_RING_TRACK ||
            s_elem == EL_RING_EXIT)
        {
            switch (s_white_cause)
            {
                case WC_START:
                    Line_SetElem(EL_START, now);
                    break;

                case WC_CORNER:
                    Line_SetElem(EL_CORNER_ADV, now);
                    break;

                case WC_EDGE:
                    Line_SetElem(EL_EDGE, now);
                    s_dir = (s_last_e > 0) ? (int8_t)1 : (int8_t)-1;
#if LC_RING_ENABLE
                    if (s_ring_mode && s_ring_edges < 255U)
                    {
                        s_ring_edges++;    /* 绕环时每过一个急弯 +1 */
                    }
#endif
                    break;

                case WC_GAP:
                    Line_SetElem(EL_GAP, now);
                    break;

                default:
                    Line_SetElem(EL_SCAN, now);
                    s_tries = 0;
                    s_dir   = (Line_Abs(s_last_e) >= 3) ? (int8_t)((s_last_e > 0) ? 1 : -1)
                                                         : (int8_t)LC_RING_DIR_FIRST;
                    break;
            }
        }

        switch (s_elem)
        {
            /* ---- 发车窗口：直行找线 ---- */
            case EL_START:
                if ((now - s_elem_tick) >= LC_START_SEARCH_MS)
                {
                    Line_SetElem(EL_SCAN, now);
                    s_tries = 0;
                    s_dir   = (int8_t)LC_RING_DIR_FIRST;
                }
                Line_Drive(s_v_out, s_v_out, left, right);
                s_state = LC_LOST;
                break;

            /* ---- 断路：保持方向直行跨过去 ---- */
            case EL_GAP:
                if (white_mm >= (uint32_t)LC_GAP_MAX_MM)
                {
                    Line_SetElem(EL_SCAN, now);   /* 缺口没跨过去，转兜底扫角 */
                    s_tries = 0;
                    s_dir   = (int8_t)LC_RING_DIR_FIRST;
                }
                keep = s_last_steer;
                if (keep >  LC_GAP_STEER_MAX) keep =  LC_GAP_STEER_MAX;
                if (keep < -LC_GAP_STEER_MAX) keep = -LC_GAP_STEER_MAX;
                Line_Drive(s_v_out + keep, s_v_out - keep, left, right);
                s_state = LC_LOST;
                break;

            /* ---- 直角：先直行到拐角，再转扫角 ---- */
            case EL_CORNER_ADV:
                if ((s_odo_c - s_elem_odo) >= (uint32_t)LC_CORNER_ADV_MM * 100U)
                {
                    Line_SetElem(EL_SCAN, now);
                    s_tries = 0;
                    s_dir   = (Line_Abs(s_last_e) >= 3) ? (int8_t)((s_last_e > 0) ? 1 : -1)
                                                         : (int8_t)LC_RING_DIR_FIRST;
                }
                Line_Drive(s_v_out, s_v_out, left, right);
                s_state = LC_LOST;
                break;

            /* ---- 折角：内轮反转急转追线 ---- */
            case EL_EDGE:
                if ((now - s_elem_tick) >= LC_EDGE_TURN_MS)
                {
                    Line_SetElem(EL_SCAN, now);   /* 追不上，交给扫角 */
                    s_tries = 0;
                }
                if (s_dir > 0)
                {
                    Line_Drive(LC_EDGE_OUTER, LC_EDGE_INNER, left, right);
                }
                else
                {
                    Line_Drive(LC_EDGE_INNER, LC_EDGE_OUTER, left, right);
                }
                s_state = LC_LOST;
                break;

            /* ---- 圆环：强制转向进环 ---- */
            case EL_RING_TURN:
                if ((now - s_elem_tick) >= LC_RING_TURN_MS)
                {
                    /* 转完还是全白 = 方向猜错了，反向再试一次 */
                    if (s_ring_tried == 0)
                    {
                        s_ring_tried = 1;
                        s_dir        = (int8_t)(-s_dir);
                        Line_SetElem(EL_RING_TURN, now);
                    }
                    else
                    {
                        /* 两个方向都不对：放弃圆环，交给扫角 */
                        s_ring_mode = 0;
                        Line_SetElem(EL_SCAN, now);
                        s_tries = 0;
                    }
                }
                if (s_dir > 0)
                {
                    Line_Drive(LC_RING_TURN_OUTER, LC_RING_TURN_INNER, left, right);
                }
                else
                {
                    Line_Drive(LC_RING_TURN_INNER, LC_RING_TURN_OUTER, left, right);
                }
                s_state = LC_LOST;
                break;

            /* ---- 兜底扫角 ---- */
            case EL_SCAN:
            default:
                if ((now - s_elem_tick) >= LC_SCAN_MS)
                {
                    s_tries++;
                    if (s_tries >= LC_SCAN_TRIES)
                    {
                        /* 两个方向都扫过了：放弃并停车 */
                        s_state = LC_GIVEUP;
                        g_line_snap_state = (uint8_t)s_state;
                        g_line_snap_elem  = (uint8_t)s_elem;
                        return s_state;
                    }
                    s_dir = (int8_t)(-s_dir);
                    Line_SetElem(EL_SCAN, now);
                }
                if (s_dir > 0)
                {
                    Line_Drive(LC_SCAN_OUTER, LC_SCAN_INNER, left, right);
                }
                else
                {
                    Line_Drive(LC_SCAN_INNER, LC_SCAN_OUTER, left, right);
                }
                s_state = LC_LOST;
                break;
        }

        g_line_snap_e     = (int16_t)s_last_e;
        g_line_snap_steer = (int16_t)s_dir;
        g_line_snap_v     = (int16_t)s_v_out;
        g_line_snap_state = (uint8_t)s_state;
        g_line_snap_elem  = (uint8_t)s_elem;
    }

    return s_state;
}

/* ==================================================================
 * 对外查询
 * ================================================================== */
LC_State_t Line_ControlState(void)
{
    return s_state;
}

int Line_ControlErr(void)
{
    return (int)g_line_snap_e;
}

uint32_t Line_ControlBlackMs(uint32_t now)
{
    if (s_band_tick == 0)
    {
        return 0;
    }
    return now - s_band_tick;
}

/* 巡线速度上限（菜单值夹过）。返回上限而不是瞬时值，
 * 这样参数页显示稳定，不会随弯道加减速来回跳。 */
int Line_RunSpeed(void)
{
    return Line_SpeedCap();
}

/* 已跑里程（mm），标定 LC_FINISH_MIN_ODO 用 */
uint32_t Line_OdoMm(void)
{
    return s_odo_c / 100U;
}

/* 直道段 steer 平均值（x10），标定 LC_TRIM_X10 用。
 * 正确标定后这个值应该接近 0；不为 0 就把它填进 LC_TRIM_X10。 */
int Line_StraightSteerX10(void)
{
    if (s_str_cnt == 0)
    {
        return 0;
    }
    return (int)(s_str_sum * 10 / (int32_t)s_str_cnt);
}
