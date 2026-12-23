#ifndef __UART_H
#define __UART_H

#include "app.h"

#define RX_BUF_SIZE  64

/* 接收环形队列深度（行数）。
 * 为什么不是单缓冲：主循环刷一次 OLED 要 15~20ms（软件 I2C 逐位延时），
 * 在这个窗口里如果先到 F 再到 S，单缓冲会被后一条覆盖 —— 而"被覆盖掉的
 * 恰好是停车的 S"是最危险的组合。8 行 = 8×64 = 512 字节 RAM，
 * F103C8T6 的 20KB 完全吃得下。 */
#define RX_Q_LEN     8

/* 接收缓冲区与标志（全局，中断和主循环共用） */
extern char             rx_buf[RX_BUF_SIZE];   /* 最近一条完整命令 */
extern volatile uint8_t rx_flag;                /* 1 = 队列里还有没处理的命令行 */
extern volatile uint8_t uart_refresh_flag;      /* 1 = var_a 被修改，需刷新屏幕 */

/* 串口错误计数（ORE/FE/NE + Receive_IT 挂载失败 + 队列溢出）。
 * 排查"蓝牙用着用着突然不响应"时，看这个数就知道是不是硬件层在丢帧。 */
extern volatile uint32_t g_uart_err_cnt;

#define UART_BAUD_LINE 115200U
#define UART_BAUD_BT     9600U
uint8_t UART_Start(void);
uint8_t UART_SetBaud(uint32_t baud);
void UART_Task(void);

/* BT: F/B/L/R/G/I every 100 ms while held; S on release; Q for status. */
typedef enum {
    BT_STOP = 0,   /* 停止 */
    BT_FWD,        /* 前进 */
    BT_BACK,       /* 后退 */
    BT_LEFT,       /* 左转 */
    BT_RIGHT,      /* 右转 */
    BT_ARC_LEFT,   /* G */
    BT_ARC_RIGHT   /* I */
} BT_State_t;

#define BT_TIMEOUT_MS      350U
#define BT_LINK_TIMEOUT_MS 500U
#define BT_DRIVE_SPEED      35
#define BT_SPIN_SPEED       25
#define BT_KICK_MS          60U
#define BT_KICK_PEAK        50

void        BT_Task(void);              /* 主循环调用：超时保护 + 离开菜单停车 */
void        BT_Stop(void);              /* 强制停车并复位状态              */
void        BT_Reset(void);             /* 进 BT 页时清空缓冲与状态，防进页前残留半行 */
int         BT_GetSpeed(void);
int         BT_GetOut(void);            /* 当前实际下发速度（含起步助推，供 OLED 显示） */
BT_State_t  BT_GetState(void);          /* 当前运动状态                    */
const char *BT_StateName(BT_State_t st);/* 状态英文名 "FWD"/"STOP"…        */
char        BT_LastCmd(void);           /* 最近收到的指令字符，0=还没有     */

#endif
