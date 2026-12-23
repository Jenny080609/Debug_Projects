#include "uart.h"
#include "motor.h"
#include "line.h"     /* LC_SPEED_CAP：遥控速度也要夹在安全上限内 */
#include <string.h>
#include <stdio.h>

/* huart1 是在 main.c 里定义的，这里必须用 extern 声明后才能使用 */
extern UART_HandleTypeDef huart1;

/* ================= 串口接收相关变量 ================= */
char             rx_buf[RX_BUF_SIZE];      /* 最近一条完整命令（兼容旧调用） */
volatile uint8_t rx_flag = 0;              /* 1 = 队列里还有没处理的命令行 */
volatile uint8_t uart_refresh_flag = 0;    /* var_a 改变后置 1 */
volatile uint32_t g_uart_err_cnt = 0;      /* 串口错误计数（ORE/FE/NE + 挂载失败 + 溢出）*/

/* 已完成的命令行环形队列。
 * 生产者只有一个（USART1 中断），消费者只有一个（主循环）：
 * head 只由中断写、tail 只由主循环写，单字节读写天然原子，不需要加锁。
 *
 * 为什么必须上队列：主循环刷一次 OLED 要 15~20ms（软件 I2C 逐位延时），
 * 这个窗口里到的第二条命令会把第一条顶掉。如果被顶掉的是停车的 S，
 * 车就会一路跑到超时才停 —— 这是"按下发 F、松开发 S"类 App 的典型事故。 */
static char              rx_q[RX_Q_LEN][RX_BUF_SIZE];
static volatile uint8_t  rx_q_head = 0;         /* 中断写位置 */
static volatile uint8_t  rx_q_tail = 0;         /* 主循环读位置 */

static char              rx_work[RX_BUF_SIZE];  /* 中断正在拼的行，和队列分开 */
static volatile uint8_t  rx_len = 0;            /* 当前已收到多少个字符 */
static uint8_t           rx_byte;               /* 中断接收用的单字节临时变量 */
static volatile uint32_t rx_last_tick = 0;      /* 最后一个字节到达的时刻 */

/* 蓝牙指令解析（定义在本文件末尾，UART_Task 里要用，先声明） */
/* Single BT mailbox: a pending stop cannot be displaced by key repeats. */
static volatile uint8_t bt_pending, bt_query, bt_port;
static volatile uint32_t bt_received;

static void BT_Queue(char c)
{
    if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
    if (c == 'Q') bt_query = 1;
    else if (c && strchr("FBLRGIS", c) && bt_pending != 'S')
    {
        bt_received = HAL_GetTick();
        bt_pending = c;
    }
}

/* ==================================================================
 * 启动第一次接收中断
 * 之后每收到一个字节，HAL 会自动进入 HAL_UART_RxCpltCallback
 * ================================================================== */
uint8_t UART_Start(void)
{
    rx_q_head  = 0;
    rx_q_tail  = 0;
    rx_len     = 0;
    rx_flag    = 0;
    rx_work[0] = '\0';
    rx_buf[0]  = '\0';

    if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1) != HAL_OK)
    {
        g_uart_err_cnt++;
        return 0;
    }
    return 1;
}

/* Main loop only. Preserve the USART pins and discard the previous protocol. */
uint8_t UART_SetBaud(uint32_t baud)
{
    uint32_t start = HAL_GetTick();
    uint8_t ok = 0;
    while (!__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC))
        if (HAL_GetTick() - start >= 20U) break;
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    bt_port = bt_pending = bt_query = 0;
    if (HAL_UART_AbortReceive(&huart1) == HAL_OK)
    {
        huart1.Init.BaudRate = baud;
        if (HAL_UART_Init(&huart1) == HAL_OK)
        {
            __HAL_UART_CLEAR_OREFLAG(&huart1);
            HAL_NVIC_ClearPendingIRQ(USART1_IRQn);
            bt_port = (baud == UART_BAUD_BT);
            ok = UART_Start();
        }
    }
    if (!ok) { bt_port = 0; g_uart_err_cnt++; }
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    return ok;
}

static void uart_end_line(void)
{
    uint8_t next;

    if (rx_len == 0) return;
    if (bt_port)
    {
        if (rx_len == 1) BT_Queue(rx_work[0]);
        else BT_Queue('S');
        rx_len = 0;
        return;
    }

    next = (uint8_t)((rx_q_head + 1U) % RX_Q_LEN);

    if (next == rx_q_tail)
    {
        /* 队列满：丢这一行，绝不去覆盖还没处理的老命令。
         * 宁可少执行一条新的，也不能把排队中的 S（停车）顶掉。 */
        g_uart_err_cnt++;
        rx_len = 0;
        return;
    }

    rx_work[rx_len] = '\0';
    memcpy(rx_q[rx_q_head], rx_work, (size_t)rx_len + 1U);
    memcpy(rx_buf, rx_work, (size_t)rx_len + 1U);   /* 兼容：rx_buf 永远是最新一条 */
    rx_q_head = next;
    rx_flag   = 1;
    rx_len    = 0;
}

/* ==================================================================
 * 串口接收完成回调：每收到一个字符进来一次
 * 收到 \n 或 \r 表示一行结束，入队
 * ================================================================== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE) != RESET)
        {
            __HAL_UART_CLEAR_OREFLAG(&huart1);
        }

        if (rx_byte == '\n' || rx_byte == '\r')
        {
            uart_end_line();
        }
        else if (rx_len < RX_BUF_SIZE - 1)
        {
            rx_work[rx_len++] = (char)rx_byte;
        }

        rx_last_tick = HAL_GetTick();

        /* 重新开启接收，等待下一个字节（必须写，否则只收一个字节）。
         * 一定要判返回值：一旦返回 HAL_BUSY，接收链就断了，
         * 现场表现是"蓝牙用着用着突然不响应，必须断电重来"。
         * g_uart_err_cnt 不为 0 就说明真的断过。 */
        if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1) != HAL_OK)
        {
            g_uart_err_cnt++;
        }
    }
}

/* ==================================================================
 * 串口错误回调：出现溢出(ORE)/帧错误等时重新挂接收
 * 不处理的话 HAL 会把接收停掉，表现为"串口突然再也收不到数据"
 * ================================================================== */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        g_uart_err_cnt++;                        /* 留证据：什么时候丢的帧 */

        __HAL_UART_CLEAR_OREFLAG(&huart1);
        if (bt_port) BT_Queue('S');
        __HAL_UART_CLEAR_FEFLAG(&huart1);
        rx_len = 0;                              /* 丢弃这半行残数据 */

        if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1) != HAL_OK)
        {
            /* 走到这说明 HAL 接收状态机卡住了（RxState 不是 READY）。
             * 强拉回 READY 再挂一次 —— 蓝牙遥控时串口哑掉等于车失去控制，
             * 这时候宁可用一点非常规手段，也不能让接收链断着。 */
            huart1.RxState = HAL_UART_STATE_READY;
            g_uart_err_cnt++;
            (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
        }
    }
}

/* ==================================================================
 * 串口任务：主循环里反复调用
 * 从队列里取命令行，"111" 修改变量；"GET A" 读取变量；其余交给蓝牙
 * ================================================================== */
void UART_Task(void)
{
    char    cmd[RX_BUF_SIZE];
    uint8_t have   = 0;
    uint8_t budget = 4;        /* 一次最多处理 4 条，防止排长队时占死主循环 */
    int     value;

    if (sys_state == MENU_BT)
    {
        /* Bare single letters are also accepted after a short idle gap. */
        __disable_irq();
        if (bt_port && rx_len && HAL_GetTick() - rx_last_tick >= 25U)
            uart_end_line();
        __enable_irq();
        return;
    }

    do
    {
        have = 0;

        /* 临界区里只做"取一条 + 挪尾指针"。64 字节 memcpy 约 3.5us，
         * 相对 115200 的 87us/字节完全可以忽略，不会丢字节。 */
        __disable_irq();
        if (rx_q_tail != rx_q_head)
        {
            memcpy(cmd, rx_q[rx_q_tail], sizeof(cmd));
            rx_q_tail = (uint8_t)((rx_q_tail + 1U) % RX_Q_LEN);
            if (rx_q_tail == rx_q_head) rx_flag = 0;   /* 队列已空 */
            have = 1;
        }
        else if (rx_len > 0 && (HAL_GetTick() - rx_last_tick) >= 100)
        {
            /* 没有换行符：100ms 内没有新字符，就认为这一条命令发完了 */
            rx_work[rx_len] = '\0';
            memcpy(cmd, rx_work, (size_t)rx_len + 1U);
            rx_len = 0;
            have = 1;
        }
        __enable_irq();

        if (!have) break;

        cmd[RX_BUF_SIZE - 1] = '\0';   /* 兜底，保证字符串安全结束 */

        /* 1. 数字命令：如 "111"，直接修改变量 a。
         *    蓝牙页里不认数字 —— 否则发个 "0" 想停车，结果只是把 var_a
         *    改成 0，车照跑不误。命令空间在蓝牙页必须是干净的。 */
        if (sys_state != MENU_BT && sscanf(cmd, "%d", &value) == 1)
        {
            var_a = value;              /* 修改全局变量 a */
            uart_refresh_flag = 1;      /* 通知主循环刷新 OLED */
        }
        /* 2. 查询命令："GET A"，把当前变量 a 的值发回上位机 */
        else if (strncmp(cmd, "GET A", 5) == 0)
        {
            printf("%d\r\n", var_a);
        }
    } while (--budget > 0);
}

/* ==================================================================
 * 蓝牙遥控（考核 6.3：前进 / 后退 / 左转 / 右转 / 停止，10 分）
 * ----------------------------------------------------------------
 * 设计要点（三条，都是"现场不出事"的关键）：
 *  1) 只在本菜单响应 —— 否则在 Information 页调试串口时发个 F，车直接冲出去
 *  2) 指令超时自动停 —— 手机断连、手指松开，车不会一直跑
 *  3) 离开菜单立即停 —— 按 4 退出时不停电机，车会带着速度跑到撞墙
 * ================================================================== */
static BT_State_t s_bt_state = BT_STOP;   /* 当前运动状态   */
static char       s_bt_cmd   = 0;
static int s_bt_out;
static uint32_t s_bt_kick_tick, s_bt_cmd_tick;

BT_State_t BT_GetState(void)   { return s_bt_state; }
char       BT_LastCmd(void)    { return s_bt_cmd;   }
int        BT_GetOut(void)     { return s_bt_out;   }

const char *BT_StateName(BT_State_t st)
{
    switch (st)
    {
        case BT_FWD:   return "FWD";
        case BT_BACK:  return "BACK";
        case BT_LEFT:  return "LEFT";
        case BT_RIGHT: return "RIGHT";
        case BT_ARC_LEFT:  return "ARC-L";
        case BT_ARC_RIGHT: return "ARC-R";
        default:       return "STOP";
    }
}

static int BT_IsSpin(BT_State_t st)
{
    return st == BT_LEFT || st == BT_RIGHT;
}

int BT_GetSpeed(void)
{
    return BT_IsSpin(s_bt_state) ? BT_SPIN_SPEED : BT_DRIVE_SPEED;
}

static void BT_Output(BT_State_t st, int v)
{
    int inner = v / 3;         /* 转弯内侧轮降速 */

    switch (st)
    {
        case BT_FWD:   Motor_Set( v,  v);      break;
        case BT_BACK:  Motor_Set(-v, -v);      break;
        case BT_LEFT:      Motor_Set(-v, v);     break;
        case BT_RIGHT:     Motor_Set(v, -v);     break;
        case BT_ARC_LEFT:  Motor_Set(inner, v);  break;
        case BT_ARC_RIGHT: Motor_Set(v, inner);  break;
        default:       Motor_Stop();           break;
    }
}

/* Only boost a forward, reverse or arc start. Short spins need fine control. */
static void BT_Apply(BT_State_t st)
{
    int v;
    uint8_t from_stop = (s_bt_state == BT_STOP);

    s_bt_state = st;
    v = BT_GetSpeed();

    if (st == BT_STOP)
    {
        s_bt_kick_tick = 0;
        s_bt_out       = 0;
        Motor_Stop();
        return;
    }

    if (from_stop && !BT_IsSpin(st))
    {
        s_bt_out       = (v > BT_KICK_PEAK) ? v : BT_KICK_PEAK;
        s_bt_kick_tick = HAL_GetTick();
    }
    else
    {
        s_bt_out       = v;          /* 已经在动：直接按目标速度，不重复助推 */
        s_bt_kick_tick = 0;
    }

    BT_Output(st, s_bt_out);
}

void BT_Stop(void)
{
    s_bt_kick_tick = 0;
    s_bt_out       = 0;
    Motor_Stop();
    s_bt_state = BT_STOP;
    g_motor_kick_enable = 1;        /* 出了 BT 菜单，把起步助推还给巡线用 */
}

/* 进 BT 页时调一次：清掉进页之前残留的半行命令。
 * 不清的话，"进页前 100ms 内收到的不带换行的一行"会在进页之后才被
 * 100ms 空闲判据 flush 出来执行，表现是"刚按 3 进蓝牙页，车自己动了一下"。 */
void BT_Reset(void)
{
    __disable_irq();
    bt_pending = bt_query = 0;
    rx_q_head = rx_q_tail;          /* 丢弃队列里所有待处理行 */
    rx_len    = 0;                  /* 丢弃半行 */
    rx_flag   = 0;
    __enable_irq();

    Motor_Stop();
    g_motor_kick_enable = 0;         /* 遥控用自己的温和助推，关掉 motor.c 的 100% kick */
    s_bt_state     = BT_STOP;
    s_bt_cmd       = 0;
    s_bt_kick_tick = 0;
    s_bt_out       = 0;
    s_bt_cmd_tick  = HAL_GetTick();  /* 从"现在"开始计时，不会一进页就判超时 */
}

/* A query never extends the motion deadline. */
void BT_Task(void)
{
    uint8_t cmd, query;
    uint32_t received, now, last_rx;
    BT_State_t next = BT_STOP;
    if (sys_state != MENU_BT)
    {
        if (s_bt_state != BT_STOP) BT_Stop();
        return;
    }

    __disable_irq();
    cmd = bt_pending;
    query = bt_query;
    received = bt_received;
    last_rx = rx_last_tick;
    bt_pending = bt_query = 0;
    __enable_irq();

    now = HAL_GetTick();
    if (cmd && now - received >= BT_TIMEOUT_MS) cmd = 'S';
    if (cmd)
    {
        switch (cmd)
        {
            case 'F': next = BT_FWD; break;
            case 'B': next = BT_BACK; break;
            case 'L': next = BT_LEFT; break;
            case 'R': next = BT_RIGHT; break;
            case 'G': next = BT_ARC_LEFT; break;
            case 'I': next = BT_ARC_RIGHT; break;
            default:  next = BT_STOP; break;
        }
        s_bt_cmd = cmd;
        s_bt_cmd_tick = received;
        if (next != s_bt_state || next == BT_STOP) BT_Apply(next);
    }

    if (s_bt_state != BT_STOP &&
        (now - s_bt_cmd_tick >= BT_TIMEOUT_MS ||
         now - last_rx >= BT_LINK_TIMEOUT_MS))
    {
        BT_Apply(BT_STOP);
        s_bt_cmd = 'S';
        printf("BT: STOP (timeout)\r\n");
        return;
    }
    if (s_bt_out > BT_DRIVE_SPEED && HAL_GetTick() - s_bt_kick_tick >= BT_KICK_MS)
    {
        s_bt_kick_tick = 0;
        s_bt_out = BT_GetSpeed();
        BT_Output(s_bt_state, s_bt_out);
    }
    if (query)
        printf("BT: %s spd=%d out=%d\r\n", BT_StateName(s_bt_state), BT_GetSpeed(), s_bt_out);
    else if (cmd)
        printf("BT: %s\r\n", BT_StateName(s_bt_state));
}
