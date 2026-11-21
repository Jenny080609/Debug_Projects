#ifndef __MOTOR_H
#define __MOTOR_H

#include "app.h"

/* 速度范围：-100 ~ 100（负值反转，0 停止） */
#define MOTOR_SPEED_MAX        100
#define MOTOR_SPEED_BASE       65    /* 通用直行速度（巡线另用 LC_BASE_SPEED） */
#define MOTOR_SPEED_TURN_INNER (-35) /* 原地转弯内侧轮速度：负值反转 */
/* ---- 三段式软启动：顶穿静摩擦 -> 建立速度 -> 回到目标速度 ---- */
#define MOTOR_KICK_SPEED      100    /* 第 1 段占空比：全力顶 */
#define MOTOR_KICK_MS         200    /* 第 1 段结束时刻 ms */
#define MOTOR_KICK2_SPEED      70    /* 第 2 段占空比：稳住速度 */
#define MOTOR_KICK2_MS        500    /* 第 2 段结束时刻 ms */
#define MOTOR_MIN_DRIVE        25    /* 最小驱动占空比：低于它电机不转，统一抬到 25 */
#define MOTOR_STOP_BRAKE       1     /* 1=停车时短接刹车（停得准）；0=滑行 */

void Motor_Init(void);              /* 初始化方向引脚 + 启动 PWM */
void Motor_Set(int left, int right);/* 直接设置左右轮速度（带方向） */
void Motor_Forward(void);           /* 直行 */
void Motor_Backward(void);          /* 后退 */
void Motor_TurnLeft(void);          /* 急左转：左轮反转，右轮正转 */
void Motor_TurnRight(void);         /* 急右转：左轮正转，右轮反转 */
void Motor_Stop(void);              /* 停止（短接刹车 / 滑行，见 MOTOR_STOP_BRAKE） */

#endif
