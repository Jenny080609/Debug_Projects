#ifndef __MOTOR_H
#define __MOTOR_H

#include "app.h"

/* 速度范围：-100 ~ 100（负值反转，0 停止） */
#define MOTOR_SPEED_MAX        100
#define CAR_SPEED_DEFAULT       40   /* 基础速度出厂默认值（菜单可改并保存）
                                       * 默认给 40 而不是上限 LC_SPEED_CAP(50)：
                                       * 留一格余量，第一次上车不会因为偏快切角 */
extern uint8_t g_car_speed;          /* 当前基础速度 0~100，巡线/直行都用它 */
#define MOTOR_SPEED_TURN_INNER (-35) /* 原地转弯内侧轮速度：负值反转 */
/* ---- 起步助推 ----
 * 只在"整车从静止起步"那一刻生效：两轮同时加一个固定的增量，
 * (right - left) 差速保持不变。
 *
 * !! 2026-12-08 改：不再"顶到 100" !!
 * 旧实现是 boost = 100 - big，巡线速度 30 会被顶成 100/100，
 * 车速瞬间翻三倍、持续 60ms（约冲出 78mm）。直道"跑过头"、
 * 弯道入口"直接冲出去"，一大半是这个 60ms 的全速脉冲干的。
 * 现在改成固定增量 +25：30 -> 55，刚好顶穿静摩擦，不改变车的行驶意图。
 * 详见 motor.c 里 Motor_Set() 上方的注释。 */
#define MOTOR_KICK_BOOST_MAX   25    /* 起步助推的最大增量（指令值单位） */
#define MOTOR_KICK_MS          60    /* 助推时长 ms（原来 100+250 两段，太长） */
#define MOTOR_MIN_DRIVE_L      25    /* 左轮启动死区占空比（实测标定）
                                       * !! 2026-12-07 拆成左右两个值 !!
                                       * 两个 TT 电机的实际死区不可能完全一样
                                       * （一个 24 一个 27 很常见）。共用一个值
                                       * 的话，线性化之后左右轮的"转速百分比"
                                       * 仍然不等，直道上会持续缓慢偏航 ——
                                       * 表现就是 0.5~1s 周期的画龙。
                                       * 标定：两个轮子分别给刚好能转的占空比。 */
#define MOTOR_MIN_DRIVE_R      22    /* 右轮启动死区占空比（实测标定）         */
#define MOTOR_MIN_DRIVE        25    /* 仅 Motor_DutyOf() 调试显示用，不参与输出*/
#define MOTOR_LINEARIZE         1    /* 1=死区补偿线性化：指令值≈实际转速百分比
                                      * 0=直接用指令值当占空比（旧行为） */
#define MOTOR_STOP_BRAKE       1     /* 1=停车时短接刹车（停得准）；0=滑行 */

/* 起步助推总开关：1=启用（巡线默认），0=关闭。
 * 为什么需要它：助推会把起步瞬间顶到 100% 占空比，12V 电池下这一下是
 * 整车最大的一次电流冲击，容易把 5V 逻辑电源拉塌导致单片机复位。
 * 蓝牙遥控是"手点一下就走"，不需要顶穿静摩擦，所以进 BT 菜单时关掉。 */
extern uint8_t g_motor_kick_enable;

void Motor_Init(void);              /* 初始化方向引脚 + 启动 PWM */
void Motor_Set(int left, int right);/* 直接设置左右轮速度（带方向） */
void Motor_Forward(void);           /* 直行 */
void Motor_Backward(void);          /* 后退 */
void Motor_TurnLeft(void);          /* 急左转：左轮反转，右轮正转 */
void Motor_TurnRight(void);         /* 急右转：左轮正转，右轮反转 */
void Motor_Stop(void);              /* 停止（短接刹车 / 滑行，见 MOTOR_STOP_BRAKE） */
int  Motor_DutyOf(int cmd);         /* 指令值 -> 实际 PWM 占空比（仅调试显示用） */

#endif
