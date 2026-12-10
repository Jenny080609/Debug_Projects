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
static void BT_HandleLine(const char *cmd);

/* ==================================================================
 * 启动第一次接收中断
 * 之后每收到一个字节，HAL 会自动进入 HAL_UART_RxCpltCallback
 * ================================================================== */
void UART_Start(void)
{
    rx_q_head  = 0;
    rx_q_tail  = 0;
    rx_len     = 0;
    rx_flag    = 0;
    rx_work[0] = '\0';
    rx_buf[0]  = '\0';

    if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1) != HAL_OK)
    {
        g_uart_err_cnt++;      /* 挂接收失败：留证据，ErrorCallback 还会兜一次 */
    }
}

/* 把中断里拼好的一行推进队列（只在中断里调用） */
static void uart_end_line(void)
{
    uint8_t next;

    if (rx_len == 0) return;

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
        __HAL_UART_CLEAR_NEFLAG(&huart1);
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
        /* 3. 其余一律交给蓝牙遥控解析（内部会判断当前是否在 BT 菜单） */
        else
        {
            BT_HandleLine(cmd);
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
static char       s_bt_cmd   = 0;         /* 最近一条指令   */

/* ---- 遥控起步助推 ----
 * 为什么需要：完全不助推时，低占空比顶不穿静摩擦，现场就是
 * "串口回 BT: FWD、车不动"。但 motor.c 的全局 kick 是 100%/60ms，
 * 12V 下这一下电流冲击会把 5V 逻辑拉塌（进 BT 页时已经关掉），而且它只在
 * Motor_Set 被再次调用时才结束 —— 遥控一条命令只下发一次，会一直卡在 100%。
 * 所以这里做一个温和版本，并由 BT_Task 精确收尾：
 *   起步 BT_KICK_MS 内用 BT_KICK_PEAK，之后落回 BT_Speed()。
 */
#define BT_KICK_MS      100
#define BT_KICK_PEAK     70
#define BT_MIN_SPEED     35   /* 遥控最低速度：设定值 0 会被兜到这里。
                               * 太低的话弧形转弯的内侧轮会被电机死区吃掉，
                               * 车看起来不是"在转"而是"歪着走" */

static int      s_bt_out       = 0;   /* 当前实际下发的速度幅值 */
static uint32_t s_bt_kick_tick = 0;   /* 0 = 不在起步助推期     */
static uint32_t s_bt_note_tick = 0;   /* "not in BT menu" 回执限频 */

/* 最后一条**有效指令**的时刻（不是"最后一个字节"的时刻）。
 * 这是修掉"心跳续命"的关键：App 的心跳包、模块连接时吐的状态串，
 * 都会刷新 rx_last_tick；如果拿它判超时，手指已经松开车却一直跑。
 * 现在只有真正被识别并执行了的指令才给超时续期。 */
static volatile uint32_t s_bt_cmd_tick = 0;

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
        default:       return "STOP";
    }
}

/* 遥控速度：夹在 [BT_MIN_SPEED, LC_SPEED_CAP]。
 * 下限不是为了"越不过电机死区"—— MOTOR_LINEARIZE=1 时任何非零指令
 * 都会被映射到 >= MOTOR_MIN_DRIVE，死区在线性化里已经补偿掉了。
 * 真正的理由有两条：v 太低时弧形转弯的内侧轮会被死区吃掉、车看着像"歪着走"；
 * 而且助推结束落到 40% 占空比时，重载车容易再次停住。 */
static int BT_Speed(void)
{
    int v = (int)g_car_speed;

    if (v > LC_SPEED_CAP) v = LC_SPEED_CAP;
    if (v < BT_MIN_SPEED) v = BT_MIN_SPEED;
    return v;
}

/* 对外暴露实际遥控速度：OLED 要显示"真在跑的值"，
 * 而不是参数页里那个可能被 LC_SPEED_CAP 夹过的设定值。 */
int BT_GetSpeed(void)
{
    return BT_Speed();
}

/* 按"状态 + 速度幅值"下发左右轮。
 * 抽出来是因为起步助推和正常行驶必须共用同一套映射。
 *
 * 转弯走弧形：两轮都正转，只把内侧降速，车边走边转，不会原地打圈。
 * 内侧取 v/3 —— 想更急就改成 v/2，想更平缓就 v/4；
 * 再小就会被电机死区（MOTOR_MIN_DRIVE=25）吃掉，看起来像单轮拖着走。 */
static void BT_Output(BT_State_t st, int v)
{
    int inner = v / 3;         /* 转弯内侧轮降速 */

    switch (st)
    {
        case BT_FWD:   Motor_Set( v,  v);      break;
        case BT_BACK:  Motor_Set(-v, -v);      break;
        case BT_LEFT:  Motor_Set(inner,  v);   break;   /* 左轮慢、右轮快 -> 向左弧线 */
        case BT_RIGHT: Motor_Set( v, inner);   break;   /* 左轮快、右轮慢 -> 向右弧线 */
        default:       Motor_Stop();           break;
    }
}

/* 把某个状态真正落到电机上：只有"从静止起步"才给助推，
 * BT_Task 到点后落回目标速度。
 * 必须只在 STOP -> 运动 时助推：App 会持续重发同一条指令，
 * 每条都重启助推会让车速在 70 和目标速度之间以 ~5Hz 来回跳。 */
static void BT_Apply(BT_State_t st)
{
    int     v         = BT_Speed();
    uint8_t from_stop = (s_bt_state == BT_STOP);

    s_bt_state = st;

    if (st == BT_STOP)
    {
        s_bt_kick_tick = 0;
        s_bt_out       = 0;
        Motor_Stop();
        return;
    }

    if (from_stop)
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

/* 解析一行指令。
 *
 * 规则（两道闸门，都收紧过）：
 *   1) 整行只取字母，转大写，丢掉标点空白 —— 兼容 "F"、"$F#"、"#F#"
 *   2) 整行字母必须**全相同**，否则整行丢弃
 *
 * 第二条同时解决两个事故：
 *   反的：原来允许 1~2 个字母，于是 "BT" 这种两字母串会被当成 B（后退），
 *         "BLUETOOTH CONNECTED" 只要截到 2 个字母也能触发，演示时手滑就冲出去。
 *   正的：手指按住持续重发时，蓝牙透传会把多条粘成 "FFFFF"，原来按
 *         n>2 整行丢弃，结果车不动 —— 现在全相同就认，重发照样生效。
 */
static void BT_HandleLine(const char *cmd)
{
    char    letters[16];
    char    c;
    uint8_t n = 0;
    uint8_t i;
    const char *p;

    /* "GET ..." 是查询类命令，绝不能当动作执行。
     * 否则发一个 "GET S" 想查状态，里面的 S 会把车停下来。 */
    if (strncmp(cmd, "GET", 3) == 0) return;

    /* 只收字母，转大写 */
    for (p = cmd; *p != '\0' && n < (sizeof(letters) - 1U); ++p)
    {
        char ch = *p;

        if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
        if (ch >= 'A' && ch <= 'Z') letters[n++] = ch;
    }
    letters[n] = '\0';

    if (n == 0) return;                 /* 空行 */

    /* 混合字母 = 模块状态串 / 误发，整行丢弃 */
    for (i = 1; i < n; i++)
    {
        if (letters[i] != letters[0]) return;
    }

    c = letters[0];
    if (strchr("FBLRSQ", c) == NULL) return;   /* 不是指令字母 */

    if (sys_state != MENU_BT)
    {
        /* 指令合法，只是人不在蓝牙页。
         * 回这一句，能把"串口根本没收到"和"收到了但菜单不对"分开。
         * 必须限频：否则手机 App 在巡线时持续发命令，每条都要 printf
         * 约 1.6ms，会直接打进 10ms 控制节拍。 */
        if ((HAL_GetTick() - s_bt_note_tick) >= 500)
        {
            s_bt_note_tick = HAL_GetTick();
            printf("BT: not in BT menu\r\n");
        }
        return;
    }

    switch (c)
    {
        case 'F': BT_Apply(BT_FWD);   break;
        case 'B': BT_Apply(BT_BACK);  break;
        case 'L': BT_Apply(BT_LEFT);  break;
        case 'R': BT_Apply(BT_RIGHT); break;
        case 'S': BT_Apply(BT_STOP);  break;
        case 'Q':                       /* 查询：不改动作、不改 Cmd，只回报 */
            printf("BT: %s spd=%d out=%d\r\n",
                   BT_StateName(s_bt_state), BT_Speed(), s_bt_out);
            return;
        default:  return;
    }

    s_bt_cmd      = c;
    s_bt_cmd_tick = HAL_GetTick();     /* 只有真正执行了动作才给超时续期 */

    /* 这一行就是评分表里"上位机显示当前运动状态"那 3 分 */
    printf("BT: %s\r\n", BT_StateName(s_bt_state));
}

/* 主循环调用：超时保护 + 离开菜单时确保停车 */
void BT_Task(void)
{
    /* 不在蓝牙菜单：只要残留着动作就停一次（之后状态是 STOP，不再重复调用） */
    if (sys_state != MENU_BT)
    {
        if (s_bt_state != BT_STOP) BT_Stop();
        return;
    }

    /* 起步助推到点：落回目标速度。
     * 必须在这里收尾 —— 遥控一条命令只下发一次，不像巡线每 10ms 重发。 */
    if (s_bt_state != BT_STOP && s_bt_kick_tick != 0 &&
        (HAL_GetTick() - s_bt_kick_tick) >= BT_KICK_MS)
    {
        s_bt_kick_tick = 0;
        s_bt_out       = BT_Speed();
        BT_Output(s_bt_state, s_bt_out);
    }

#if BT_LINK_TIMEOUT_MS > 0
    /* 链路看门狗（锁存模式下的断连保护）。
     * 用"最后一个字节"而不是"最后一条有效指令"：锁存时指令只来一次，
     * 拿指令计时会让车必然在 N 秒后自己停 —— 那就回到"只走一段"了。 */
    if (s_bt_state != BT_STOP &&
        (HAL_GetTick() - rx_last_tick) >= BT_LINK_TIMEOUT_MS)
    {
        BT_Apply(BT_STOP);
        printf("BT: STOP (link lost)\r\n");
    }
#endif

#if BT_TIMEOUT_MS > 0
    /* 只看"最后一条有效指令"的时刻。
     * 用 rx_last_tick 的话，App 心跳、模块状态串都会续命，
     * "手指松开车还在跑"这个最危险的情况反而永远不触发超时。 */
    if (s_bt_state != BT_STOP &&
        (HAL_GetTick() - s_bt_cmd_tick) >= BT_TIMEOUT_MS)
    {
        BT_Apply(BT_STOP);
        printf("BT: STOP (cmd timeout)\r\n");
    }
#endif
}
