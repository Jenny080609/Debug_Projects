#ifndef __LINE_H
#define __LINE_H

#include "app.h"

#define LINE_SENSOR_NUM   5      /* 5 路循迹传感器 */

/* 初始化 5 路传感器引脚（PB0/PB1/PB5/PB3/PB4，上拉输入） */
void        Line_Init(void);

/* 读取 5 路传感器，返回 "11111" 这样的 5 位字符串
 * 0 = 压黑线，1 = 白底
 */
const char *Line_ReadSensors(void);

/* ==================================================================
 * 巡线模块 V2（2026-12-07 重写）
 *
 * 结构上分成五层，每层单独可测、单独可调：
 *   1) 采样统计   5 路 -> cnt + 原始偏差 e_raw（0/±5/±10/±15/±20 五档）
 *   2) 位置估计   α-β 滤波器：把 5 档台阶抹成连续量，并给出横向速度 vel
 *   3) 元素识别   黑带(十字/起跑/终点) / 断路 / 直角 / 折角 / 圆环
 *   4) 转向       P(e_pred) + D(vel)，带斜率限制与内轮余量钳位
 *   5) 速度规划   按 |e| 和 |vel| 自动降速，直道快、弯道慢
 *
 * 相比旧版的三处关键改动：
 *   A. 偏差不再直接进 P/D。5 档台阶进 P 就是阶梯指令，进 D 就是假脉冲。
 *      现在先用 α-β 估计出连续位置 pos 和横向速度 vel，
 *      P 用"预测位置" e_pred = pos + vel × LC_LEAD_TICKS，
 *      D 直接用 vel —— 提前量治延迟，vel 治量化抖。
 *   B. 距离判据一律用"虚拟里程计"（按实际下发速度累加），
 *      不再用固定毫秒数。速度一变，所有按时间写的判据就全错。
 *   C. 速度会自己降：|e| 大或 |vel| 大时自动收速度，
 *      所以基础速度可以比旧版高一点，整体反而更稳。
 * ================================================================== */

/* ---------------- 1. 控制节拍 ---------------- */
#define LC_TICK_MS            10    /* 控制周期 10ms                       */
#define LINE_TICK_DIV         10    /* SysTick 1ms 分频 10 -> 10ms 节拍     */

/* ---------------- 2. α-β 位置估计 ----------------
 * 每拍： pred  = pos + vel
 *        resid = e_raw - pred
 *        pos  += ALPHA × resid
 *        vel  += BETA  × resid
 * ALPHA 越大跟得越紧（越接近原始台阶），越小越平滑但越滞后。
 * BETA  决定横向速度的估计快慢。
 * 调法：直道还有小抖 -> ALPHA 6->5；弯道跟不上 -> ALPHA 6->7。 */
#define LC_AB_ALPHA_X10      10     /* 位置修正系数 1.0 = 直通原始 e（12-10 对照实验）*/
#define LC_AB_BETA_X10        2     /* 恢复速度估计：D 项要靠它（KD>0 才生效）*/
#define LC_LEAD_TICKS         0     /* 0 = 提前量关闭（12-10 对照实验）     */
#define LC_E_CLAMP            25    /* 估计位置夹幅（x10 档位单位）         */
#define LC_VEL_CLAMP          6     /* 横向速度夹幅（档/拍）                */

/* ---------------- 3. 转向 ----------------
 * e_pred 单位是"档位 x10"：0=正中，±10=偏一路，±20=偏两路（视场边缘）。
 * steer 单位是"半差速"：left = v + steer，right = v - steer。
 * e>0（线在右）-> steer>0 -> 左轮快 -> 车右转。 */
#define LC_KP                16     /* 比例：|e|=10 给 16（复刻老版 0ec6a7a）*/
#define LC_KP_KNEE           12     /* 分段拐点：超过它加第二段斜率         */
#define LC_KP_HI              6     /* 第二段斜率：|e|=20 时总共 32（原 28+4）*/

/* 偏差死区：把偏差先减掉这么多再乘 KP（不是"小于它就不修"）。
 * 2 = 0.2 格 = 2.4mm。5 路数字量在中心附近会在 0 和 ±5 之间跳，
 * 没有死区时这个"跳"被放大成 ±9 的舵量，就是直道高频抖的来源。
 * 只削小偏差：e=5 由 8 降到 5，e=10 由 16 降到 13，弯道大偏差几乎不变。 */
#define LC_ERR_DEADBAND       2

/* ---- D 项：软饱和，不再硬钳 ----
 * 2026-12-13 曾试过 11-28 的"差分→低通→限幅→×KD/10"链，
 * 但整数截断会把 D 吃成 0（dr=1 时 lpf=0，d=0），实测更抖，已回退。
 * 教训：这条链在 KD=4 下等于关掉 D，本车需要 D 来压过冲。 */
#define LC_KD                 20     /* 阻尼（本项乘的是 vel/16，单位更小，系数要大些）*/
#define LC_D_SOFT_KNEE        8     /* D 项软拐点：|d| 超过它开始压缩       */
#define LC_D_OUT_MAX         16     /* D 项硬上限：只兜底，正常碰不到       */

#define LC_STEER_MAX         40     /* 转向总量限幅（名义值）
                                     * !! 实际更严格的限制在下面"内轮余量"：
                                     * lim = v - LC_WHEEL_MIN，v=30 时只有 24，
                                     * 所以这个 40 基本不会生效。调参时看 lim，
                                     * 别看这个 40 —— 否则会误以为"还有余量"。 */
/* 斜率限制（LC_STEER_SLEW / _HI / LC_SLEW_KNEE）已于 2026-12-13 整体删除：
 * 它是纯相位滞后，没有闭环依据。见 line.c 控制段的说明。 */
#define LC_WHEEL_MIN          6     /* 内轮至少保留的速度，防内轮掉进死区   */

/* ---------------- 3.1 常驻差速偏置（治左右电机不对称）----------------
 * 两个 TT 电机转速不可能完全一致，直道上即使 e=0 车也会缓慢偏航。
 * 没有编码器，这个常值偏差只能靠反馈硬扛 —— 表现就是 0.5~1s 周期的画龙。
 * LC_TRIM 把这部分"本来就该打的常驻差速"挪到前馈里，
 * 反馈只管剩下的残差，摆动幅值会明显收窄。
 *
 * 标定方法（必做）：
 *   1) LC_TRIM_X10 先填 0，烧录后在长直道上跑一次；
 *   2) 停车后看串口打印的 "TRIM avg=xx"（直道段 steer 的平均值，x10）；
 *   3) 把这个值原样填进 LC_TRIM_X10（符号相同），再跑一次确认 avg 接近 0。
 * 例：avg=+18 表示车一直在往右打才能走直 -> 填 18。 */
#define LC_TRIM_X10           0     /* 常驻差速偏置，x10（+20 = 常驻右打 2）*/

/* ---------------- 3.2 自适应 trim（慢积分，治常值偏航）----------------
 * 为什么还要这个：LC_TRIM_X10 是手工填的定值，换电池、换轮子、地面变了
 * 就要重标。而"左轮比右轮快"这个偏差在每次上车时都不一样。
 *
 * 做法：只在"连续 250ms 都压在正中"的直道段，用 e_pred 的慢积分微调 trim。
 *   - 门控（直道 + 压线路数<=2 + 发车 3s 之后）保证弯道里绝不会学；
 *   - 增益极小（每 250ms 只加一次 e），约 20s 收敛，来不及被噪声带跑；
 *   - 限幅 ±6.0 steer，就算学错了也不至于把车带沟里。
 *
 * 这就是"没有编码器时唯一能给常值扰动做积分的办法"。它不是 PID 的 I 项：
 * I 项对每一拍误差积分，会被量化噪声和弯道污染；这个只对"直道稳态"积分。
 *
 * 上车验证：跑一段长直道再停车，看串口 SCORE 行的 trim 值是否稳定下来，
 * 且直道段 e 的均值接近 0。学反了（trim 越跑越大且摆得更凶）就把
 * LC_TRIM_ADAPT_ENABLE 改 0。 */
#define LC_TRIM_ADAPT_ENABLE  0     /* 0=关（12-10 对照实验）；1=启用自适应 trim */
#define LC_TRIM_ADAPT_TICKS   25    /* 连续这么多拍(250ms)直道才更新一次    */
#define LC_TRIM_ADAPT_GAIN     1    /* 每次更新：trim_x100 += e_pred*GAIN   */
#define LC_TRIM_ADAPT_MAX    600    /* 自适应 trim 限幅 ±6.00（= steer±6）  */
#define LC_TRIM_ADAPT_DELAY 3000    /* 发车后这么久才开始学（避开起步瞬态） */

/* ---------------- 4. 速度规划 ----------------
 * v_target = v_cap - |e_pred|×LC_V_E_GAIN/10 - |vel|×LC_V_VEL_GAIN
 * 再夹到 [LC_SPEED_MIN, v_cap]，并限制每拍加减速幅度。
 * v_cap = 菜单速度 g_car_speed 夹到 LC_SPEED_CAP。 */
#define LC_SPEED_CAP         40     /* 巡线速度上限（菜单设再高也只到这）
                                     * 30 -> 40（2026-12-13）：复刻 11-28 的工况做对照。
                                     * 11-28 是 CAP=50、实车稳定；本机 30 抖、40 待验。
                                     * 40 时 lim = v - 6 = 34（30 时只有 24），P 更少打满；
                                     * 每米行程的修正力度也降 25%，延迟按时间从
                                     * 138ms 缩到约 104ms。
                                     * 若 40 仍然抖：说明速度不是根因，回 30，
                                     * 转去标 LC_TRIM_X10 / 逐轮死区 / 换模拟量传感器。 */
#define LC_SPEED_MIN         20     /* 巡线速度下限（内轮还能带动）           */
#define LC_V_E_GAIN           0     /* 弯道降速已关闭（2026-12-13）：
                                     * 原来 |e| 每 10 降 7 速度，|e|=20 时
                                     * v 从 30 掉到 20，lim=v-6 也跟着从 24
                                     * 掉到 14 -> 明明最需要转向，权限却被砍 35%。
                                     * 11-28 版本全程恒速，没有这个耦合。
                                     * 改 0 后 PlanSpeed 退化成"恒速 + 起步斜坡"。*/
#define LC_V_VEL_GAIN         0     /* 0=断开速度耦合（12-10 对照实验）      */
#define LC_V_ACCEL            1     /* 每拍最多加速多少                     */
#define LC_V_DECEL            3     /* 每拍最多减速多少（减要快）           */

/* ---------------- 5. 虚拟里程计 ----------------
 * 没有编码器，所以用"下发的速度"积分出走了多远。
 * 标定：base=30 时实测约 0.4m/s，即每拍 4mm；
 *       4mm / 30 = 0.133mm = 13.3 (x0.01mm)，取 133/10。
 * 换电池/换轮子后要重新标这个值（跑固定距离数拍数）。 */
#define LC_ODO_PER_SPEED     133    /* x0.01mm / 速度单位 / 拍              */

/* ---------------- 6. 黑带：十字 / 起跑线 / 终点线 ----------------
 * 横线与传感器阵列平行，压上去 5 路全黑 —— 十字、起跑线、终点线
 * 在传感器上完全同构，只能靠"跑了多远"区分终点。
 * !! LC_FINISH_MIN_ODO 必须现场标定 !!
 *   跑完一整圈后看 OLED 上的里程（或串口打印），取 0.6 倍填进来。
 *   半路十字就停 -> 调大；跑完不停绕第二圈 -> 调小。 */
#define LC_BAND_MIN_CNT       5     /* 5 路全黑才算横线                     */
#define LC_BAND_MIN_MS       25     /* 横线至少持续这么久（防单帧毛刺）     */
#define LC_START_IGNORE_MS 3000     /* 发车 3s 内压到的横线是起跑线，不算终点*/
#define LC_FINISH_MIN_ODO 600000    /* 跑够这么远（x0.01mm = 6m）才认终点   */
#define LC_FINISH_FORCE_MS 120000   /* 兜底：120s 一定停，不许无限绕圈      */

/* ---------------- 7. 全白成因 ----------------
 * 同样是 5 路全白，四种成因动作完全相反，进入全白那一拍判一次：
 *   起跑窗口 -> 直行找线
 *   断路     -> 保持方向直行跨过去
 *   直角     -> 先直行到拐角，再原地转向
 *   折角     -> 内轮反转急转追线
 *   其它     -> 兜底扫角 */
#define LC_START_SEARCH_MS  800     /* 发车后这段时间内全白 = 还没压上线    */

#define LC_LOST_DEBOUNCE      3     /* 连续这么多拍(30ms)全白才确认丢线。
                                     * 数字灰度单帧漏检很常见，漏 1~2 帧时
                                     * 保持"上次转向的一半"继续走，不触发元素动作。
                                     * !! 11-28 版本有这一段，V3 重写时漏掉了 !!
                                     * 后果：车摆到 |e|>=15 时漏一帧，成因被判成
                                     * WC_EDGE -> EL_EDGE 内轮反转 -18 -> 甩头，
                                     * 甩头又更容易漏帧，形成正反馈。 */

#define LC_GAP_MAX_E          5     /* 全白前 |e| 不超过它 = 直线进缺口     */
#define LC_GAP_STRAIGHT_TICKS 15    /* 必须连续这么多拍(150ms) |e|<=LC_GAP_MAX_E
                                     * 才允许判断路。
                                     * !! 2026-12-07 新增 !!
                                     * 原来只看"丢线前最后一拍的 |e|"，
                                     * 结果车刚进弯、线还没滑出视场时
                                     * 最后一次读到的 e 仍然很小 -> 弯道被
                                     * 误判成断路 -> 车直行 260mm 冲出赛道。
                                     * 弯道里不可能连续 150ms 偏差都这么小。 */
#define LC_GAP_MAX_MM       220     /* 断路允许直行的最远距离
                                     * （缺口 120mm + 前置 55mm + 45mm 余量）*/
#define LC_GAP_STEER_MAX      8     /* 跨缺口时沿用上次转向，但最多带 8    */

#define LC_CORNER_SEEN_MS   400     /* 距上次横线这么短时间内又全白 = 直角 */
#define LC_CORNER_MIN_CNT     3     /* 全白前最后压黑 >=3 路 = 正对拐角（L 形）*/
#define LC_CORNER_MAX_E       8     /* 判直角要求压线时 |e| 小（正对拐角）  */
#define LC_CORNER_ADV_MM     60     /* 直角后先直行这么远（≈传感器前置）    */

#define LC_EDGE_ENTER_E      15     /* 全白前 |e| 达到它 = 线从边缘溜走     */
#define LC_EDGE_TURN_MS     150     /* 折角急转最长持续（超时转扫角）       */
#define LC_EDGE_INNER       (-18)   /* 折角急转：内轮反转                   */
#define LC_EDGE_OUTER        50     /* 折角急转：外轮速度                   */

#define LC_SCAN_MS          600     /* 兜底扫角单向时长（约 300°）          */
#define LC_SCAN_OUTER        55     /* 扫角外轮                             */
#define LC_SCAN_INNER      (-25)    /* 扫角内轮反转（差速 110 -> 约 500°/s）*/
#define LC_SCAN_TRIES         2     /* 两个方向各试一次，都找不到就放弃     */

/* ---------------- 8. 圆环 ----------------
 * 机制不是认形状，而是"分叉 -> 试错进环 -> 绕 -> 再遇分叉出环"。
 * 分叉判据必须排除十字：十字是 5 路全黑，分叉是 3~4 路（两条线夹角小）。
 * !! 第一次实车建议先设 LC_RING_ENTER_ENABLE=0，用串口确认分叉判据
 *    不会误触发，再改成 1。误判会把车直接带进环里绕死。 */
#define LC_RING_ENABLE        1     /* 圆环总开关                           */
#define LC_RING_ENTER_ENABLE  0     /* 1 = 允许强制转向进环
                                     * !! 2026-12-07 改成 0 !!
                                     * 急弯上线是斜着穿过阵列的，18mm 的线
                                     * 斜压在 48mm 跨度上完全可能盖住 3 路，
                                     * 于是弯道被当成圆环分叉 -> 车去做 350ms
                                     * 强制转向 -> 直接不会走弯道了。
                                     * 等直线/弯道/十字/断路/直角都稳了，
                                     * 再用串口确认分叉判据不会误触发，然后才开。 */
#define LC_RING_JUNC_MIN_CNT  3     /* 分叉候选：压黑路数下限               */
#define LC_RING_JUNC_MAX_CNT  4     /* 分叉候选：压黑路数上限（5 是十字）   */
#define LC_RING_JUNC_TICKS    3     /* 候选至少持续 3 拍，滤单帧跳变        */
#define LC_RING_JUNC_MAX_E    8     /* 分叉时 |e| 要小（正对分叉点）        */
#define LC_RING_TURN_MS     350     /* 进环强制转向时长（约 60°）           */
#define LC_RING_TURN_INNER    0     /* 进环：内轮停转                       */
#define LC_RING_TURN_OUTER   55     /* 进环：外轮快                         */
#define LC_RING_DIR_FIRST     1     /* 第一次试的方向：+1 右转 / -1 左转    */
#define LC_RING_MIN_EDGES     2     /* 至少转过这么多个弯才允许出环         */
#define LC_RING_EXIT_MASK_MM 300    /* 出环后屏蔽分叉的距离（直行离开）     */
#define LC_RING_TIMEOUT_MM  6000    /* 进环后最远走这么远（防死循环）       */

/* ---------------- 9. 日志与逐拍缓冲（诊断用，比赛前改回 0）----------------
 * 控制在 SysTick 中断里跑，日志只占主循环：中断里绝不 printf。
 * LC_TRACE_ENABLE=1 时每拍写一条，停车后由 main.c 的 Trace_Dump 一次倒出。 */
#define LC_LOG_ENABLE         1
#define LC_LOG_PERIOD_MS    100
#define LC_TRACE_ENABLE       1
#define LC_TRACE_LEN       1024     /* 1024 拍 × 10ms ≈ 10.2 秒             */
#define LC_BLACK_LOG          1     /* 打印横线持续时长，标定 LC_BAND_MIN_MS*/
#define LC_RING_LOG           0     /* 圆环事件日志（会阻塞中断，慎开）     */

typedef enum
{
    LC_NORMAL = 0,   /* 正常循迹（含十字直行通过） */
    LC_LOST   = 1,   /* 脱线找线                   */
    LC_FINISH = 2,   /* 到达终点                   */
    LC_GIVEUP = 3    /* 找线超时，放弃并停车       */
} LC_State_t;

typedef struct {
    uint16_t t;      /* 距发车毫秒（uint16 够跑 65s 一圈）                  */
    int8_t   e;      /* 估计偏差 x10（已含提前量）                          */
    int8_t   steer;  /* 实际下发半差速                                      */
    int8_t   p;      /* P 项                                                */
    int8_t   d;      /* D 项（软饱和之后的值）                              */
    int8_t   v;      /* 本拍基础速度 v                                      */
    int8_t   l;      /* 左轮指令（= v + steer）                             */
    int8_t   r;      /* 右轮指令（= v - steer）                             */
    uint8_t  cnt;    /* 压线路数                                            */
    uint8_t  state;  /* LC_State_t                                          */
} LC_TraceRec_t;     /* 10 字节，1024 条 = 10KB */

extern LC_TraceRec_t     g_trace_buf[LC_TRACE_LEN];
extern volatile uint32_t g_trace_total;  /* 累计拍数，兼作环形写指针 */
extern volatile int8_t   g_line_snap_p;  /* 最近一拍 P 项            */
extern volatile int8_t   g_line_snap_d;  /* 最近一拍 D 项            */

/* 中断里写、主循环里读的控制快照（只用于日志，不参与控制） */
extern volatile int16_t  g_line_snap_e;      /* 最近一次估计偏差 x10     */
extern volatile int16_t  g_line_snap_steer;  /* 最近一次实际转向量       */
extern volatile uint8_t  g_line_snap_cnt;    /* 本周期压线路数           */
extern volatile uint8_t  g_line_snap_state;  /* LC_State_t               */
extern volatile uint8_t  g_line_black_evt;   /* 1 = 刚结束一条横线       */
extern volatile uint32_t g_line_black_ms;    /* 该横线持续时长(ms)       */
extern volatile int16_t  g_line_snap_v;      /* 当前下发基础速度         */
extern volatile int16_t  g_line_snap_vel;    /* 估计横向速度（档/拍）    */
extern volatile uint32_t g_line_snap_odo;    /* 累计里程 x0.01mm         */
extern volatile uint8_t  g_line_snap_elem;   /* 当前元素状态（调试用）   */

/* 返回 1 表示本次是 10ms 控制节拍；SysTick 里据此立刻调用控制 */
uint8_t    Line_TickIsr(void);
void       Line_ControlReset(uint32_t now);
LC_State_t Line_ControlStep(const char *s, uint32_t now, int *left, int *right);
LC_State_t Line_ControlState(void);
int        Line_ControlErr(void);            /* 最近一次估计偏差（x10）        */
uint32_t   Line_ControlBlackMs(uint32_t now);/* 当前横线已持续毫秒（标定用）  */
int        Line_RunSpeed(void);              /* 巡线实际下发的速度            */
uint32_t   Line_OdoMm(void);                 /* 已跑里程（mm），标定终点用    */
int        Line_StraightSteerX10(void);      /* 直道段 steer 平均值（x10）
                                               * 标定 LC_TRIM_X10 用，无样本返回 0 */

/* 圈末质量指标（"裁决函数"上板）。
 * 调参时不要用眼睛判断"好没好"，看这五个数做单变量对比：
 *   n        有效统计拍数（正常循迹拍）
 *   rms_e    偏差 RMS（x10）：摆动幅度，越小越贴线
 *   osc      e 过零次数（|e|>2 才算）：直道摆了几下
 *   sat_pct  转向被内轮余量钳住的拍数占比(%)：饱和说明转向"打到底"了
 *   trim_x100 自适应 trim 当前值（x100），不是 0 说明左右轮真的不对称 */
void       Line_Score(int *n, int *rms_e, int *osc, int *sat_pct, int *trim_x100);

#endif
