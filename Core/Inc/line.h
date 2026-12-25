#ifndef LINE_H
#define LINE_H

#include "app.h"

#define LINE_SENSOR_NUM        5
#define LC_TICK_MS            10

/* 先在菜单调速度。普通巡线时，左轮 = 速度 + 转向，右轮 = 速度 - 转向。 */
#define LC_SPEED_MIN          20
#define LC_SPEED_CAP          40    /* 蓝牙也使用这个上限 */
#define LC_KP                 16    /* P 增益为 16/10 */
#define LC_KD                  4    /* D 作用于平滑后的偏差变化量 */
#define LC_ERR_DEADBAND        2    /* 先扣除小偏差，减轻直道摆动 */
#define LC_CENTER_LIMIT        3    /* 偏差在半格内时，单轮最多加减 3 */
#define LC_STEP_LIMIT          7    /* 普通巡线单探头偏一格 */
#define LC_BEND_STEP_LIMIT    10    /* 弯道记忆或分叉中保留原纠偏力度 */
#define LC_KP_KNEE            12    /* 超过这个偏差后加强转向 */
#define LC_KP_HI               6
#define LC_WHEEL_MIN           6    /* 正常巡线时内轮保持前进 */

/* 按图上从起点向下发车。分叉时 1 选右支，-1 选左支，0 关闭选支。 */
#define LC_RING_DIR            1
#define LC_FORK_TICKS          2    /* 连续几拍看到两条分开的黑线才选支 */
#define LC_RING_ENTER_GUIDE_MS 180U
#define LC_RING_EXIT_GUIDE_MS  160U
#define LC_RING_EARLY_MM      1000U /* require extra fork evidence */
#define LC_RING_MIN_MM        1400U /* normal confirmation threshold */
#define LC_RING_MAX_MM      4500    /* 错过出口后解除绕环状态 */

/* 无编码器。速度 30 时，每 10 ms 估算前进 3.99 mm。 */
#define LC_ODO_PER_SPEED     133
#define LC_FINISH_MIN_MM    6000    /* 前 6 m 不判终点 */
#define LC_FINISH_PAIR         1    /* 图上终点前 190 mm 有十字，单横线赛道改为 0 */
#define LC_PAIR_MIN_MM       100
#define LC_PAIR_MAX_MM       290
#define LC_BAND_TICKS          3    /* 连续全黑确认横线 */
#define LC_RUN_TIMEOUT_MS 120000U

/* 五路持续全白才判丢线，任一路重新压黑立即清零计时。 */
#define LC_LOST_DEBOUNCE       3    /* 第 3 拍开始处理弯道或断路，不直接停车 */
#define LC_LOST_STOP_MS      400U   /* 普通路段从首次全白计时，找线不延长时限 */
#define LC_SEARCH_STEER        3    /* 普通找线时单轮增减量 */
#define LC_SEARCH_BACK_MS    150U   /* 改向一次 */
#define LC_SEARCH_END_MS     300U   /* 结束找线，低速直行 */
#define LC_STRICT_STOP         0    /* 1：所有路段都按普通时间停车，不能跨长断路 */
#define LC_GAP_MAX_E           5
#define LC_GAP_STRAIGHT_TICKS 15
#define LC_WHITE_MAX_MS      800U   /* 连续全白的最长时间，含断路 */
#define LC_BEND_SPEED         16    /* 弯道入口及刚找回线时的速度上限 */
#define LC_BEND_TURN_LIMIT    14    /* 降速阶段普通巡线的最大转向量 */
#define LC_TURN_RECOVER_TICKS 18    /* 急转后重新见黑：先保持低速收敛180ms再恢复基础速度 */
#define LC_EXIT_STEP           1    /* 回中后每 10 ms 恢复的速度 */
#define LC_EXIT_SOFT_TICKS    12    /* 急转重新见线后最多缓和 120 ms */
#define LC_EXIT_EDGE_TICKS     4    /* 仍在外侧时最多缓和 40 ms */
#define LC_EXIT_TURN_LIMIT     7
#define LC_CORNER_ADV_MM      18    /* 从首次全白起，边走边转的估算距离 */
#define LC_CORNER_MEMORY       8    /* 允许黑线从同侧三路移到外沿，或短暂回中 */
#define LC_PIVOT_BRAKE_MS     20U  /* One brake pulse on corner exit */
#define LC_PIVOT_MS          400U   /* 直角和折角都从首次反转内轮开始计时 */
#define LC_PIVOT_INNER       (-25)
#define LC_PIVOT_OUTER        45
#define LC_EDGE_OUTER         40
#define LC_EDGE_INNER        (-15)
#define LC_EDGE_ENTER_E       15
#define LC_EDGE_SOFT_MS       60U   /* 最外侧丢线后先向前纠偏，避免短暂漏检时反转 */
#define LC_EDGE_CENTER_MS    120U   /* 靠近中心后丢线，等待相邻探头接回 */

/* 保留停车统计和横线时长，默认不输出长串逐拍记录。 */
#define LC_BLACK_LOG           1
#define LC_LOG_ENABLE          0
#define LC_LOG_PERIOD_MS     100
#define LC_TRACE_ENABLE        1

typedef enum {
    LC_NORMAL, LC_LOST, LC_FINISH, LC_GIVEUP
} LC_State_t;

void        Line_Init(void);
const char *Line_ReadSensors(void);  /* 从左到右，0 黑、1 白 */
uint8_t     Line_TickIsr(void);
void        Line_ControlReset(uint32_t now);
LC_State_t  Line_ControlStep(const char *s, uint32_t now, int *left, int *right);
LC_State_t  Line_ControlState(void);
int         Line_ControlErr(void);
uint32_t    Line_ControlBlackMs(uint32_t now);
const char *Line_StopReason(void);
uint32_t    Line_StopWhiteMs(void);
int         Line_RunSpeed(void);
uint32_t    Line_OdoMm(void);
int         Line_StraightSteerX10(void);
void        Line_Score(int *n, int *rms_e, int *osc, int *sat_pct, int *trim_x100);

extern volatile int16_t g_line_snap_e, g_line_snap_steer;
extern volatile uint8_t g_line_snap_cnt, g_line_snap_state;
extern volatile uint8_t g_line_black_evt;
extern volatile uint32_t g_line_black_ms;

#if LC_TRACE_ENABLE
#define LC_TRACE_LEN 12008U  /* timeout plus final tick, multiple of 8 */
#define LC_TRACE_DETAIL 200U
uint8_t Line_TraceMode(void);
typedef struct {
    uint16_t t;
    int8_t e, p, d, v, l, r;
    uint8_t cnt, state, sensors, mode;
} LC_TraceRec_t;

extern volatile uint32_t g_trace_total;
extern volatile int8_t g_line_snap_p, g_line_snap_d;
extern volatile int16_t g_line_snap_v;
#endif

#endif
