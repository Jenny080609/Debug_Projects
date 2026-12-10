#ifndef __LINE_H
#define __LINE_H

#include "app.h"

#define LINE_SENSOR_NUM   5      /* 5 路循迹传感器 */

/* 初始化 5 路传感器引脚（PB0/PB1/PB5/PB3/PB4，上拉输入） */
void Line_Init(void);

/* 读取 5 路传感器，返回 "11111" 这样的 5 位字符串
 * 0 = 压黑线，1 = 白底
 */
const char *Line_ReadSensors(void);

/* ==================================================================
 * 循迹控制（阶段 1：比例 + 微分（PD）+ 事件驱动状态机）
 * ================================================================== */

/* ---------------- 速度与转向 ----------------
 * 转向量 steer = P + I + D（位置式 PID）
 *   P = Kp × (e − 死区)         偏得越多修得越多
 *   I = Ki × Σe                 消除弯道上的恒定稳态误差（车不再一直贴着外沿）
 *   D = Kd × de/dt              抵消车头惯性，抑制过冲
 * 全部用整数运算，偏差 e、转向 steer 都以 10 为单位放大。
 */
/* 基础速度改为运行期变量 g_car_speed（定义在 motor.c，由参数菜单修改） */
#define LC_KP                18   /* 比例系数：偏差 x10 后乘它，再除 10        */
#define LC_KI                 0   /* 积分系数：默认关闭！
                                   * 每 10ms 累加 e*KI，e=10、KI=2 时 100ms 就顶满
                                   * LC_INT_MAX=20 的转向量，等于一个"出手很晚但很猛"的
                                   * 比例项 → 直道上慢速大摆。等 P/D 调稳后再从 1 试。 */
#define LC_KD                 4   /* 微分系数：偏差变化率归一化到 10ms 后乘它。
                                   * 8 -> 4：5 路是数字量，e 只会在 0/10/20 上直接跳，
                                   * 大 Kd 把每次跳变都放大成一次转向尖峰，真车上就是左右甩头 */
#define LC_ERR_DEADBAND       2   /* 偏差死区（x10），小于它不做比例修正，防抖 */
#define LC_INT_ERR_MAX       12   /* 积分分离：|偏差| 超过它先不积分（x10），
                                   * 防止大偏差时积分饱和把车甩出去            */
#define LC_INT_MAX           20   /* 积分项限幅：I 最多贡献 20 的转向量（抗饱和）*/
#define LC_STEER_MAX         40   /* 转向量总限幅：P+I+D 叠加也不许超过它      */
#define LC_WHEEL_MIN          8   /* 差速后内轮至少要剩这么多：见 line.c 的动态钳位 */
#define LC_D_LIMIT           10   /* 微分项限幅：压住单帧尖峰（已按 10ms 归一化）*/

/* 巡线速度上限：菜单里存的速度再大，巡线也只用到这个值。
 * 40 -> 50：仿真 base 20~50 全通过（折角 30~90° / 直角 / 断路 / 直道，56/56）。
 * 再往上就是物理天花板：视场只有 ±33mm，而电机从发指令到车头转过来有
 * 150~250ms 滞后，超过 50 会开始"转向还没生效、线已经出视场"的切角脱线。
 * !! 改这个值之后 LC_FINISH_MIN_MS 必须重新标定 —— 跑一圈的时间会跟着变。 */
#define LC_SPEED_CAP         50
#define LC_SPEED_MIN         25   /* 巡线下限：设定值填 0 时会被兜到这里。
                                   * 不能太低：line.c 的转向上限是 base-LC_WHEEL_MIN，
                                   * 15 时只剩 ±7（内外轮 22/8），直线能走、急弯转不过来。
                                   * 25 时上限 ±17，参数页设 0~20 也能拐弯。 */

/* ---------------- 脱线找线 / 扫角 ---------------- */
#define LC_LOST_DEBOUNCE      3   /* 连续 3 次(30ms)全白才确认丢线，防瞬时漏检 */
#define LC_START_SEARCH_MS   1000 /* 发车后 1s 内全白=还没压上线，直行找线     */

/* ---- 扫角：所有"找不到线"的最终兜底 ----
 * !! 这里修掉了一个数学错误，它是折角一直过不去的真正原因 !!
 * 旧参数是"转 400ms -> 反向 500ms -> 再反向 500ms"。
 * 按内轮 18 / 外轮 45 算，角速度约 110°/s，第一段 400ms 只转 44°，
 * **根本不到 90°**。于是第二段反向扫回 -11°、第三段又转回 +44°，
 * 车永远在 ±44° 之间来回摆动，90° 直角在数学上就不可能被找到。
 * 这也解释了为什么"降速也没用"—— 这是几何问题，不是速度问题。
 *
 * 现在改成"单向长扫 + 反向长扫"：
 *   每段 1600ms ≈ 280°，两段共 560°，无论拐角朝哪个方向都必然覆盖。
 * 角速度提高到 176°/s 也不会漏线：线宽 18mm、传感器前置 60mm，
 * 可见角度窗口约 17°，176°/s 下每 10ms 只转 1.76°，采得到 9 个点。
 */
#define LC_SCAN_MS          1600  /* 单向最长扫描时间（约 280°）              */
#define LC_SCAN_OUTER         55  /* 扫描时外轮速度                           */
#define LC_SCAN_INNER       (-25) /* 扫描时内轮反转，差速 80 -> ω≈176°/s      */

/* ---------------- 全白成因判定 ----------------
 * 同样是"5 路全白"，三种成因的正确动作完全相反，不能再共用一条时间窗：
 *   折角（线从边缘溜走）   -> 内轮停 + 外轮快，前进式急转追过去
 *   直角（先撞过一条横线） -> 先直行越过线宽，再原地长扫
 *   断路（直线进入缺口）   -> 保持方向直行跨过去
 */
#define LC_CORNER_SEEN_MS    400  /* 距上次 5 路全黑 400ms 内又全白 = 直角/T 型 */
#define LC_CORNER_MIN_CNT      3  /* 全白前最后压黑 >=3 路 = 压着拐角的 L 形过去，
                                   * 而不是正对着一个断开的缺口（断路只有 1~2 路）*/
#define LC_CORNER_DELAY_MS   300  /* 直角后先直行这么久，再扫角。
                                   * 这个值必须约等于"传感器前置距离 / 车速"：
                                   * 全白发生时车轴还在拐角后方约 60mm（就是传感器前置距离），
                                   * 只前进 16mm 就原地转的话，传感器扫过 90° 时最近那一路
                                   * 离新线段还差 1mm 压不到，车会一路转过头才碰到"来路"的线。
                                   * 300ms @ base=40 约 60mm，正好让车轴走到拐角上。
                                   * 使用时按 Line_ScaleMs() 随速度缩放。 */
#define LC_EDGE_TURN_MS      600  /* 折角急转最长持续（约 66°）                */
#define LC_EDGE_INNER          0  /* 折角急转：内轮停转（不反转，保留前进分量）*/
#define LC_EDGE_OUTER         50  /* 折角急转：外轮快                          */

/* 时间窗缩放基准：LC_GAP_MS 这类"按毫秒写的距离判据"都要按 REF/当前速度 缩放。
 * 因为真正决定成败的是"走了多远"，不是"走了多久"。 */
#define LC_REF_SPEED          40

/* 断路缺口：全白 <= 它就保持方向直行跨过去，超过才认为是真丢线。
 * 这个值必须按"距离"理解，不是按"时间"：
 *   全白持续 = (缺口长 120mm + 传感器前置约 60mm) / 车速
 *   base=40 时约 900ms，留 20% 余量取 1100（速度仿真实测：
 *   900 时 base=45/50 会卡在临界，1100 全部通过）。
 *   之前改成 300 是算错了 —— 300ms 只走 60mm，车会在缺口正中间就开始乱找。
 * 实际使用时这个毫秒数会再乘 LC_REF_SPEED/当前速度 做缩放，
 * 所以速度降一半，允许直行的时间自动翻倍。
 * 注意：只要重新压到线，这段直行会立刻结束，1100 只是"放弃直行"的上限。 */
#define LC_GAP_MS           1100
#define LC_GAP_STEER_MAX      8   /* 跨缺口时沿用上次转向，但最多只带 8，防止斜冲 */

/* ---------------- 黑带（十字 / 起跑线 / 终点线） ----------------
 * 判终点用「5 路全黑（cnt>=5）+ 跑够时间」：
 *   起跑线/终点线 = 横跨主线的短横线，车压上去 5 路全黑
 *   十字          = 两条 18mm 线交叉，车压上去同样 5 路全黑
 * 两者在 5 路传感器上完全同构，无法靠宽度区分 —— 所以只能用时间窗：
 * 跑够 LC_FINISH_MIN_MS 之后遇到的第一个 5 路全黑，判为终点。
 *
 * !! LC_FINISH_MIN_MS 必须现场标定 !!
 *   步骤：先按 1 发车、跑完一圈后按 4 手动停车，记下 OLED 上的单圈时间 T，
 *         然后把这里改成 0.6 × T（单位 ms）。
 *   现象对照：
 *     跑完不停、绕第二圈 -> 这个值太大，调小
 *     半路（十字处）就停   -> 这个值太小，调大
 * 默认 30s 只是"先让车能跑"的保守值，绕 3200x2400 地图一圈大约 60~90s。
 */
#define LC_BLACK_BAND_MIN     5   /* 5 路全黑才算黑带（= 横跨视场的横线）      */
#define LC_CROSS_MIN_MS      50   /* 黑带持续 >=50ms 才确认，防单帧毛刺        */
#define LC_START_IGNORE_MS 3000   /* 发车 3s 内压到的黑带 = 起跑线，不算终点   */
#define LC_FINISH_MIN_MS  30000   /* 跑够这么久之后的第一个横线才判终点（标定）*/
#define LC_FINISH_FORCE_MS 120000 /* 兜底：120s 一定停，绝不允许无限绕圈       */

/* ---------------- 极限转向（直角 / 折线 / 六边形尖角） ----------------
 * !! 默认已关闭（LC_LIMIT_ENABLE = 0）!!
 *
 * 关闭原因（这是"一通乱走"的头号根因）：
 *   原入口条件是 |e| >= 20 且 cnt == 1，而"只有最外侧一路压线"在真车循迹
 *   时是每时每刻都在发生的正常瞬态，不是遇到尖角。一旦进入，输出是
 *   内轮 -20（反转）+ 外轮 55，差速远大于 5 路传感器的视场宽度 ——
 *   车在 10ms 内姿态变化就超过整个视场，下一次采样线已经跑到另一边，
 *   符号翻转退出，紧接着反方向又满足 |e| = 20，于是再进一次。
 *   这是个没有阻尼的 bang-bang 极限环：车原地左右甩，而且每次进入都会
 *   清掉积分和微分状态，PID 永远建立不起来。
 *
 * 重新启用的前提（三个都改完再开 1）：
 *   1) 内轮改成"停转(0)"而不是反转，保留前进分量，姿态可控
 *   2) 进入必须连续 LC_LIMIT_DEBOUNCE 个节拍都满足（去抖）
 *   3) 退出加最小保持时间 LC_LIMIT_MIN_MS，防止在 15/20 之间来回跳
 */
#define LC_LIMIT_ENABLE       0   /* 1=启用；当前保持 0，先让车能稳定走直线和缓弯 */
#define LC_LIMIT_ENTER       20   /* |e| 达到它就进入极限转向                 */
#define LC_LIMIT_EXIT        10   /* |e| 降到它才退出                         */
#define LC_LIMIT_EDGE        15   /* 全白前的 |e| 曾达到它 = 线是"从边缘掉出去"的 */
#define LC_LIMIT_INNER        0   /* 极限转向：内侧轮停转（原来是 -20 反转，太猛）*/
#define LC_LIMIT_OUTER       50   /* 极限转向：外侧轮速度                     */
#define LC_LIMIT_HOLD_MS    600   /* 压线中极限转向的兜底超时，防卡死在转向状态 */
#define LC_LIMIT_DEBOUNCE     3   /* 连续 3 个节拍(30ms)满足才真正进入        */
#define LC_LIMIT_MIN_MS      80   /* 进入后至少保持 80ms，否则一进去就退造成抖动 */
/* 注：原来还有 LC_LIMIT_MAX_MS / LC_LIMIT_START_MS，是给"全白中极限转向"用的。
 * 现在全白走的是 WC_EDGE 那一套（LC_EDGE_*），这两个宏已无引用，删掉。 */

/* ---------------- 环岛（六边形 / 八边形 / 圆环） ----------------
 * 机制不是"认出形状"，而是"数边"：
 *   接点分叉 -> 边数清零 -> 每过一次急弯 +1 -> 再次遇到接点就直行出环
 * 各环角数不一样（六边形中途 5 个、八边形 8 个），所以出口用"再次遇到接点"
 * 而不是"数到 6"，这样三种环岛共用一套逻辑，不用分别标定。
 *
 * !! 进环方向为什么必须"试错" !!
 *   六边形的顶点正骑在主线正中，两条斜边关于主线**对称**张开；
 *   八边形是一条竖线到底后分成两条对称横线。
 *   5 路传感器在这种情况下看到的是 cnt=3~4 且 e≈0，
 *   几何上根本没有"环在左还是在右"的信息。
 *   所以只能先朝一个方向转 60°，转完看有没有压到线：
 *     压到线 = 方向对，继续绕；全白 = 方向错，反向转回来再试。
 *
 * 三重保险（任何一环失效都不会绕死）：
 *   1) 出环屏蔽窗口：确认出环后强制直行，避免立刻又被接点吸回去
 *   2) 边数下限：至少要转过 2 个角才允许出环，防止刚进环就退出
 *   3) 总超时：进环超过 10s 无条件屏蔽接点，宁可少走一段也不允许死循环
 */
#define LC_RING_ENABLE        1   /* 环岛总开关（接点识别 + 数边 + 出环）    */
#define LC_RING_ENTER_ENABLE  0   /* 1 = 允许"强制转向进环"。
                                   * 先留 0：只用串口确认接点判据对不对，
                                   * 判据确认后再开，避免误判把车带进环里绕死 */
#define LC_RING_LOG           0   /* 1 = 打印接点/进出环事件               */
#define LC_BLACK_LOG          0   /* 1 = 黑带结束时打印"固件看到的"持续时长，
                                   * 标定 LC_CROSS_MIN_MS 用，测完改回 0 */

#define LC_RING_JUNC_CNT      3   /* 压黑 3 路以上才算接点候选（5 路全黑是十字）*/
#define LC_RING_JUNC_TICKS    3   /* 候选至少持续 3 拍(30ms)，滤掉单帧跳变    */
#define LC_RING_TURN_MS     350   /* 进环强制转向时长（差速 55 -> 约 60°）    */
#define LC_RING_TURN_INNER    0   /* 进环：内侧轮停转                          */
#define LC_RING_TURN_OUTER   55   /* 进环：外侧轮快                            */
#define LC_RING_DIR_FIRST     1   /* 第一次试的方向：+1 右转 / -1 左转        */
#define LC_RING_MIN_EDGES     2   /* 转过这么多个角才允许出环                  */
#define LC_RING_EXIT_MASK_MS 1200 /* 出环后屏蔽接点的时长（直行离开接点区）   */
#define LC_RING_TIMEOUT_MS  10000 /* 进环总超时，超了无条件退出               */

/* ---------------- 控制节拍 ---------------- */
#define LINE_TICK_DIV         10  /* SysTick 1ms 分频 10 -> 10ms 控制节拍      */

typedef enum
{
    LC_NORMAL = 0,   /* 正常循迹（含十字直行通过） */
    LC_LOST   = 1,   /* 脱线找线                   */
    LC_FINISH = 2,   /* 到达终点                   */
    LC_GIVEUP = 3    /* 找线超时，放弃并停车       */
} LC_State_t;

/* 10ms 控制节拍标志：SysTick 里置 1，主循环消费后清 0 */
extern volatile uint8_t g_line_tick;

/* ===== 适配 Core 版 main.c / stm32f1xx_it.c（2026-12-07 换回 Debug 版 line.c 时补）=====
 * Core 的 stm32f1xx_it.c 里是 `if (Line_TickIsr()) App_LineTickIsr();`，
 * 也就是"控制直接在 SysTick 中断里执行"。Debug 版原本是 void + 主循环消费标志位，
 * 这里把签名改成返回 uint8_t，让中断链路保持不变：
 *   控制留在中断里 -> 采样间隔恒定 10ms，不被 OLED/printf 推后
 *   （仿真：R300 弯道峰峰 6.06mm（中断）vs 11.95mm（主循环））
 * g_line_tick 仍然保留并照常置位，兼容 Debug 版 Line_ControlReset 里的清零。 */
uint8_t    Line_TickIsr(void);          /* 在 SysTick_Handler 里调用；返回 1 = 本次是 10ms 节拍 */
void       Line_ControlReset(uint32_t now);
LC_State_t Line_ControlStep(const char *s, uint32_t now, int *left, int *right);
LC_State_t Line_ControlState(void);
int        Line_ControlErr(void);       /* 最近一次偏差（x10）                */
uint32_t   Line_ControlBlackMs(uint32_t now); /* 当前黑带已持续毫秒（标定用） */
int        Line_RunSpeed(void);            /* 巡线实际使用速度（已按 LC_SPEED_MIN/LC_SPEED_CAP 夹过） */

/* ==================================================================
 * 以下为 Core 版 main.c 依赖的诊断/日志接口（Debug 版 line.c 原本没有）。
 * 换回 Debug 版控制逻辑时一并补上，否则 main.c 编不过 / trace 静默失效。
 * ================================================================== */

/* ---------------- 运行日志 ---------------- */
#define LC_LOG_ENABLE         1   /* 1 = 主循环每 LC_LOG_PERIOD_MS 打一行 e/c/s/st */
#define LC_LOG_PERIOD_MS    100
/* 注：LC_BLACK_LOG 已在上面定义（Debug 版原值 0）。Core 的 main.c 用它控制
 * 黑带结束时打印 "B<ms>"，由 main.c 自己置标志、不在中断里 printf。 */

/* ---------------- 逐拍环形缓冲（诊断用，比赛前改回 0）----------------
 * 中断里每拍写一条，停车后主循环一次性倒出。
 * 不直接调小 LC_LOG_PERIOD_MS 的原因：主循环刷 OLED 15~20ms、9600 打一行 21ms，
 * 追不上 10ms 节拍，采样相位随机，量出来的周期是混叠的。
 * 环形覆盖：始终保留"最近 LC_TRACE_LEN 拍"，能抓到中途/弯道才出现的摆动。 */
#define LC_TRACE_ENABLE      1
#define LC_TRACE_LEN      1024     /* 1024 拍 × 10ms ≈ 10.2 秒 */

typedef struct {
    uint32_t t;      /* 距发车毫秒（uint32：环形覆盖会记录到 60s 以后，uint16 会回绕）*/
    int8_t   e;      /* 偏差 x10（-20..20）   */
    int8_t   steer;  /* 实际下发半差速        */
    int8_t   p;      /* P 项                  */
    int8_t   d;      /* D 项                  */
    uint8_t  cnt;    /* 压线路数              */
    uint8_t  state;  /* LC_State_t            */
} LC_TraceRec_t;     /* 12 字节 */

extern LC_TraceRec_t     g_trace_buf[LC_TRACE_LEN];
extern volatile uint32_t g_trace_total;  /* 累计拍数，兼作环形写指针 */
extern volatile int8_t   g_line_snap_p;  /* 最近一拍 P 项          */
extern volatile int8_t   g_line_snap_d;  /* 最近一拍 D 项          */

/* 中断里写、主循环里读的控制快照（只用于日志，不参与控制） */
extern volatile int16_t  g_line_snap_e;      /* 最近一次正常循迹偏差 x10 */
extern volatile int16_t  g_line_snap_steer;  /* 最近一次实际转向量       */
extern volatile uint8_t  g_line_snap_cnt;    /* 本周期压线路数           */
extern volatile uint8_t  g_line_snap_state;  /* LC_State_t               */
extern volatile uint8_t  g_line_black_evt;   /* 1 = 刚结束一条黑带       */
extern volatile uint32_t g_line_black_ms;    /* 该黑带持续时长(ms)       */

#endif
