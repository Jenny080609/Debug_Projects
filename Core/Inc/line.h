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

/* 辅助判断：5 路全压黑线 / 5 路全在白底 */
uint8_t Line_IsAllBlack(void);
uint8_t Line_IsAllWhite(void);

/* ==================================================================
 * 循迹控制（阶段 1：连续比例控制 + 事件驱动状态机）
 * ================================================================== */

/* ---------------- 速度与转向 ---------------- */
#define LC_BASE_SPEED        38   /* 直行基础速度 0~100（降低后差速行程才够，避免被 MIN_DRIVE 截断） */
#define LC_KP                18   /* 比例系数：偏差 x10 后乘它，再除 10        */
#define LC_ERR_DEADBAND       2   /* 偏差死区（x10），小于它不做修正，防抖     */

/* ---------------- 脱线找线 ---------------- */
#define LC_LOST_DEBOUNCE      3   /* 连续 3 次(30ms)全白才确认丢线，防瞬时漏检 */
#define LC_LOST_TURN_MS     500   /* 第 1 段：朝丢线方向小半径转 500ms         */
#define LC_LOST_SWEEP_MS    700   /* 第 2 段：反向回扫 700ms                   */
#define LC_LOST_SPIN_MS     700   /* 第 3 段：原地慢转 700ms                   */
#define LC_LOST_INNER        30   /* 找线时内轮速度（低于 25 不转）            */
#define LC_LOST_OUTER        60   /* 找线时外轮速度                            */
#define LC_LOST_SPIN_INNER  (-25) /* 原地旋转：内轮反转                        */
#define LC_LOST_SPIN_OUTER   45   /* 原地旋转：外轮正转                        */
#define LC_START_SEARCH_MS   1000 /* 发车后 1s 内全白=还没压上线，直行找线     */

/* ---------------- 黑带 / 终点 ---------------- */
#define LC_BLACK_BAND_MIN     5   /* 5 路全黑才算黑带（十字/起跑/终点），避免斜压线误判 */
#define LC_FINISH_BLACK_MS   100  /* 黑带连续 >=100ms 判终点（按实车 Blk: 读数标定）*/
#define LC_FINISH_MIN_MS    5000  /* 起跑后至少 5s 才允许判终点               */
#define LC_ARM_MS            200  /* 起步 200ms 后才允许"武装"终点判定        */
#define LC_MAX_RUN_MS     120000  /* 兜底：单次运行最长 120s，超时强制停车     */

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

void       Line_TickIsr(void);          /* 在 SysTick_Handler 里调用          */
void       Line_ControlReset(uint32_t now);
LC_State_t Line_ControlStep(const char *s, uint32_t now, int *left, int *right);
LC_State_t Line_ControlState(void);
int        Line_ControlErr(void);       /* 最近一次偏差（x10）                */
uint32_t   Line_ControlBlackMs(uint32_t now); /* 当前黑带已持续毫秒（标定用） */

#endif
