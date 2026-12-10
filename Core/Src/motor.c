#include "motor.h"

/* htim3 定义在 main.c，这里用 extern 声明 */
extern TIM_HandleTypeDef htim3;

/* 当前基础速度（掉电保存，见 param.c） */
uint8_t g_car_speed = CAR_SPEED_DEFAULT;

/* ================= TB6612 引脚定义 =================
 * A 路（左轮）：PWMA=PA6(TIM3_CH1)，AIN1=PB12，AIN2=PB13
 * B 路（右轮）：PWMB=PA7(TIM3_CH2)，BIN1=PB14，BIN2=PB15
 * ==================================================== */
#define AIN1_PORT   GPIOB
#define AIN1_PIN    GPIO_PIN_12
#define AIN2_PORT   GPIOB
#define AIN2_PIN    GPIO_PIN_13

#define BIN1_PORT   GPIOB
#define BIN1_PIN    GPIO_PIN_14
#define BIN2_PORT   GPIOB
#define BIN2_PIN    GPIO_PIN_15

/* 把 -100~100 的速度值限制在合法范围 */
static int limit_speed(int s)
{
    if (s >  MOTOR_SPEED_MAX) return  MOTOR_SPEED_MAX;
    if (s < -MOTOR_SPEED_MAX) return -MOTOR_SPEED_MAX;
    return s;
}

/* 单路电机输出：speed > 0 正转，speed < 0 反转，0 停止
 * 注意 TIM3 的 ARR = 99，所以占空比直接就是 0~100
 */
static void set_one_motor(GPIO_TypeDef *in1_port, uint16_t in1_pin,
                          GPIO_TypeDef *in2_port, uint16_t in2_pin,
                          TIM_HandleTypeDef *htim, uint32_t channel,
                          int speed, int min_drive)
{
    speed = limit_speed(speed);

#if MOTOR_LINEARIZE
    /* ---------- 执行器线性化（死区补偿） ----------
     * 直流减速电机在 duty < min_drive 时堵转不转，转速与 (duty − 死区)
     * 近似成正比。这里做逆变换，让"指令值"真正等于"转速百分比"：
     *     指令 0   -> 停止
     *     指令 1   -> 死区+1（刚好能转的最慢速度）
     *     指令 100 -> 100% 占空比
     * 好处：Kp 才有物理意义；差速不会被"硬抬到 25"吃掉；
     *       低速不再半转半不转，转弯和找线都变干脆。
     * 注意 0 必须保持 0，否则停车失效。
     * !! min_drive 由调用方按左右轮分别传入（见 Motor_Set）!!
     */
    if (speed > 0)
        speed = min_drive +
                (MOTOR_SPEED_MAX - min_drive) * speed / MOTOR_SPEED_MAX;
    else if (speed < 0)
        speed = -(min_drive +
                  (MOTOR_SPEED_MAX - min_drive) * (-speed) / MOTOR_SPEED_MAX);
#else
    /* 旧行为：非零速度硬抬到死区上限 */
    if (speed > 0 && speed < min_drive) speed = min_drive;
    if (speed < 0 && speed > -min_drive) speed = -min_drive;
#endif

    if (speed > 0)                          /* 正转 */
    {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(htim, channel, (uint32_t)speed);
    }
    else if (speed < 0)                     /* 反转 */
    {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(htim, channel, (uint32_t)(-speed));
    }
    else                                    /* 停止：短接刹车 或 滑行 */
    {
#if MOTOR_STOP_BRAKE
        /* TB6612：IN1=IN2=1 为短接刹车，比 IN1=IN2=0 的滑行停得更干脆 */
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
#else
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
#endif
        __HAL_TIM_SET_COMPARE(htim, channel, 0);
    }
}

/* 指令值 -> 实际写入 TIM3 的占空比（含死区线性化）。
 * 只用于调试显示，不参与控制，避免和 set_one_motor 里的映射各写一套后失配。 */
int Motor_DutyOf(int cmd)
{
    cmd = limit_speed(cmd);

#if MOTOR_LINEARIZE
    if (cmd > 0)
        return MOTOR_MIN_DRIVE +
               (MOTOR_SPEED_MAX - MOTOR_MIN_DRIVE) * cmd / MOTOR_SPEED_MAX;
    if (cmd < 0)
        return -(MOTOR_MIN_DRIVE +
                 (MOTOR_SPEED_MAX - MOTOR_MIN_DRIVE) * (-cmd) / MOTOR_SPEED_MAX);
#endif
    return cmd;
}

/* ================= 初始化 ================= */
void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB12~PB15：方向控制，推挽输出 */
    GPIO_InitStruct.Pin  = AIN1_PIN | AIN2_PIN | BIN1_PIN | BIN2_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* 启动两路 PWM（PA6/PA7 的复用配置由 MX_TIM3_Init 完成） */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

    Motor_Stop();
}

/* ================= 起步助推 =================
 * 直流减速电机静摩擦大，低速带不动静止的车，起步瞬间需要额外顶一下。
 *
 * !! 必须"两轮加同一个增量"，绝不能"把慢的那一轮单独抬上来" !!
 * 旧实现是 out = max(speed, KICK)：
 *   巡线发车时 left=8, right=72，会被替换成 100 / 100，
 *   左右差速当场归零。而发车后的那 250ms 恰恰是最需要差速
 *   把车头掰回线上的窗口 —— 车会笔直冲出去，等 PID 反应过来
 *   线已经在视场外了。现场表现就是"一发车就乱走"。
 * 现在改成加性助推：boost 只给一个固定增量（MOTOR_KICK_BOOST_MAX），
 * 两轮加同样多的量，(right - left) 这个差速原封不动。
 * !! 2026-12-08 再次收紧：旧版 boost = 100 - big，巡线 30 会被顶成 100/100，
 *    60ms 的全速脉冲约冲出 78mm，是直道"跑过头"的直接原因。
 *    现在固定 +25，只够顶穿静摩擦，不改变行驶意图。 */
static int      s_prev_left  = 0;
static int      s_prev_right = 0;
static uint32_t s_kick_tick  = 0;   /* 0 = 未在助推 */

uint8_t g_motor_kick_enable = 1;    /* 1=启用起步助推；蓝牙遥控时置 0 */

void Motor_Set(int left, int right)
{
    uint8_t from_stop = (s_prev_left == 0 && s_prev_right == 0 &&
                         (left != 0 || right != 0));

    if (!g_motor_kick_enable)          /* 助推被关闭（蓝牙遥控）：直接输出 */
    {
        s_kick_tick = 0;
    }
    else
    {
        if (from_stop && s_kick_tick == 0)
            s_kick_tick = HAL_GetTick();   /* 整车由静止起步：开始助推计时 */

        if (s_kick_tick != 0)
        {
            if ((HAL_GetTick() - s_kick_tick) >= MOTOR_KICK_MS)
            {
                s_kick_tick = 0;                   /* 助推结束，回到正常输出 */
            }
            else if (left >= 0 && right >= 0 && (left != 0 || right != 0))
            {
                /* 只有"真的要走"才助推。
                 * 少了 (left != 0 || right != 0) 这个条件，助推的 60ms 内调用
                 * Motor_Stop() 会被算成 big=0、boost=100，停车变成两轮全速冲。 */
                int big   = (left > right) ? left : right;
                int boost = MOTOR_KICK_BOOST_MAX;

                if (big + boost > MOTOR_SPEED_MAX)     /* 别顶爆 100 */
                    boost = MOTOR_SPEED_MAX - big;

                if (boost > 0)                     /* 两轮同加 -> 差速不变 */
                {
                    left  += boost;
                    right += boost;
                }
            }
        }
    }

    set_one_motor(AIN1_PORT, AIN1_PIN, AIN2_PORT, AIN2_PIN,
                  &htim3, TIM_CHANNEL_1, left, MOTOR_MIN_DRIVE_L);   /* A 路 = 左轮 */
    set_one_motor(BIN1_PORT, BIN1_PIN, BIN2_PORT, BIN2_PIN,
                  &htim3, TIM_CHANNEL_2, right, MOTOR_MIN_DRIVE_R);  /* B 路 = 右轮 */

    s_prev_left  = left;
    s_prev_right = right;
}

/* ================= 常用动作 ================= */
void Motor_Forward(void)
{
    Motor_Set(g_car_speed, g_car_speed);
}

void Motor_Backward(void)
{
    Motor_Set(-(int)g_car_speed, -(int)g_car_speed);
}

/* 急左转：左轮反转（减速），右轮正转（全速） */
void Motor_TurnLeft(void)
{
    Motor_Set(MOTOR_SPEED_TURN_INNER, (int)g_car_speed);
}

/* 急右转：左轮正转（全速），右轮反转（减速） */
void Motor_TurnRight(void)
{
    Motor_Set((int)g_car_speed, MOTOR_SPEED_TURN_INNER);
}

void Motor_Stop(void)
{
    Motor_Set(0, 0);
}
