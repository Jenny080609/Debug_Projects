/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app.h"
#include "key.h"
#include "led.h"
#include "oled.h"
#include "uart.h"
#include "line.h"
#include "motor.h"
#include "beep.h"
#include "param.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
  * @brief printf 重定向：所有 printf 输出通过 USART1 发送
  * @note  Keil 需勾选 Use MicroLIB
  *
  * 这里直接写数据寄存器 + 轮询 TXE，不再调用 HAL_UART_Transmit。
  * 原因：HAL_UART_Transmit 每个字符都会持 __HAL_LOCK，若此时上位机正好
  * 发来一个字节，接收中断回调里的 HAL_UART_Receive_IT 会返回 HAL_BUSY，
  * 而返回值没人检查 -> 接收中断从此再也不会重新挂上，
  * 现场表现就是"串口用着用着突然没反应，必须断电重来"。
  */
int fputc(int ch, FILE *f)
{
  (void)f;
  while ((USART1->SR & USART_SR_TXE) == 0) { }
  USART1->DR = (uint16_t)(ch & 0xFF);
  return ch;
}

/* ================= 巡线全局状态 =================
 * 控制已经在 SysTick 中断里执行（App_LineTickIsr），
 * 下面这些变量会被中断读写，必须 volatile。 */
volatile uint8_t  line_running     = 0;   /* 0=停车，1=跑圈中 */
volatile uint32_t line_start_tick  = 0;   /* 发车时刻（HAL_GetTick） */
volatile uint32_t line_lap_ms      = 0;   /* 本圈用时（毫秒） */
volatile uint8_t  line_end_reason  = 0;   /* 0=未跑/已退出 1=正常到终点 2=丢线放弃 3=行驶中手动停 */
volatile uint8_t  line_event       = 0;   /* 中断置位：1=到终点 2=放弃，主循环处理 */
static volatile char line_pre[LINE_SENSOR_NUM];  /* 全白前最后一次见黑的五路读数 */
uint32_t line_ui_tick              = 0;   /* 显示计时（只在主循环用） */

/* OLED一行16字符：时间/原因文本长度变化时补空格，避免残留旧字符。 */
static void Line_PadDisplay(char *buf)
{
  uint8_t n = 0;

  while (buf[n] != '\0') n++;
  while (n < 16) buf[n++] = ' ';
  buf[n] = '\0';
}
#if LC_TRACE_ENABLE
#include <string.h>
typedef struct {
    LC_TraceRec_t tail[LC_TRACE_DETAIL];
    uint8_t samples[LC_TRACE_LEN];   /* five sensor bits + three low mode bits */
    uint8_t high[LC_TRACE_LEN/8];    /* fourth mode bit */
    uint16_t first_ms;
} TraceData;
static TraceData trace;
static uint8_t legacy;
static void Trace_Pack(uint32_t index, const LC_TraceRec_t *r)
{
    unsigned w = index % LC_TRACE_LEN;
    uint8_t mask = 1U << (w & 7);
    if (!index) trace.first_ms = r->t;
    trace.samples[w] = r->sensors | ((r->mode & 7U) << 5);
    if (r->mode & 8U) trace.high[w/8] |= mask;
    else trace.high[w/8] &= ~mask;
}
#endif

#if LC_LOG_ENABLE
static uint32_t line_log_tick      = 0;   /* 运行日志计时 */
#endif

/* 循迹的所有可调参数都移到了 line.h 的 LC_xxx，这里只留旧的调试开关 */
#define LINE_DEBUG_LOG          0     /* 1=串口输出巡线日志（已由 LC_LOG_ENABLE 取代） */

/* ==================================================================
 * 10ms 巡线控制：由 SysTick 中断直接调用。
 * 放在中断里，OLED / 串口 / 按键再慢也推不后控制节拍。
 * 这里绝对不能 printf / HAL_Delay：结束事件只置标志，由主循环做蜂鸣和打印。
 * ================================================================== */
void App_LineTickIsr(void)
{
    const char *s;
    int        sp_l = 0, sp_r = 0;
    LC_State_t st;

    if (!line_running) return;

    s  = Line_ReadSensors();
    st = Line_ControlStep(s, HAL_GetTick(), &sp_l, &sp_r);
    if (g_line_snap_cnt > 0)
    {
        for (int i = 0; i < LINE_SENSOR_NUM; i++) line_pre[i] = s[i];
    }

    g_line_snap_steer = (int16_t)((sp_l - sp_r) / 2);
    g_line_snap_state = (uint8_t)st;

#if LC_TRACE_ENABLE
    {
        /* 写在自增之前：第 1 条记录落在下标 0，环形缓冲不留空槽 */
        uint16_t w = (uint16_t)(g_trace_total % LC_TRACE_DETAIL);
        LC_TraceRec_t *r = &trace.tail[w];

        r->t     = (uint16_t)(HAL_GetTick() - line_start_tick);
        r->e     = (int8_t)g_line_snap_e;
        r->p     = g_line_snap_p;
        r->d     = g_line_snap_d;
        r->v     = (int8_t)g_line_snap_v;
        r->l     = (int8_t)sp_l;
        r->r     = (int8_t)sp_r;
        r->cnt   = g_line_snap_cnt;
        r->state = (uint8_t)st;
        /* 五路数字量各占一位，导出时还原为原有的五位字符串。 */
        r->sensors = 0;
        for (int i = 0; i < LINE_SENSOR_NUM; i++)
            if (s[i] == '1') r->sensors |= 1U << i;
        r->mode = Line_TraceMode();

        Trace_Pack(g_trace_total, r);
        g_trace_total++;                       /* 已写条数，兼作环形写指针 */
    }
#endif

    if (st == LC_FINISH || st == LC_GIVEUP)
    {
        Motor_Stop();                          /* 到终点 / 找线超时：停车 */
        line_lap_ms     = HAL_GetTick() - line_start_tick;
        line_running    = 0;
        line_end_reason = (st == LC_FINISH) ? 1 : 2;
        line_event      = (st == LC_FINISH) ? 1 : 2;
    }
    else
    {
        Motor_Set(sp_l, sp_r);                 /* 比例差速输出 */
    }
}

#if LC_TRACE_ENABLE
/* 16 页日志紧靠参数页之前。Keil 链接时使用实际装载区末地址防止覆盖固件。 */
#define TRACE_ADDR  0x0800BC00U
#define TRACE_END   0x0800FC00U
#define TRACE_MAGIC 0xC103U
#define OLD_LEN 1200U
extern const unsigned char Load$$LR$$LR_IROM1$$Limit[];
typedef struct {
    uint32_t total;
    uint16_t crc, magic;
    union { TraceData data; LC_TraceRec_t old[OLD_LEN]; } payload;
} TraceFlash;
typedef char TraceFits[(sizeof(TraceFlash) <= TRACE_END - TRACE_ADDR) ? 1 : -1];
static const TraceFlash *const saved_trace = (const TraceFlash *)TRACE_ADDR;
static uint8_t trace_saved, trace_failed;

static uint16_t Trace_Crc(uint32_t total, const void *data, unsigned bytes)
{
    const uint8_t *p = (const uint8_t *)data;
    uint16_t crc = 0xffff;
    for (unsigned i = 0; i < sizeof(total) + bytes; i++)
    {
        crc ^= i < sizeof(total) ? (uint8_t)(total >> (8 * i)) : *p++;
        for (int bit = 0; bit < 8; bit++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

static void Trace_Load(void)
{
    if ((uint32_t)Load$$LR$$LR_IROM1$$Limit > TRACE_ADDR) return;
    uint32_t total = saved_trace->total;
    if (!total) return;
    if (saved_trace->magic == 0xC102U)
    {
        unsigned bytes = (total < OLD_LEN ? total : OLD_LEN) * sizeof(LC_TraceRec_t);
        if (Trace_Crc(total, saved_trace->payload.old, bytes) != saved_trace->crc) return;
        legacy = 1; /* Dump directly from flash until a new run starts. */
    }
    else
    {
        if (saved_trace->magic != TRACE_MAGIC ||
            Trace_Crc(total, &saved_trace->payload.data, sizeof(trace)) != saved_trace->crc) return;
        trace = saved_trace->payload.data;
    }
    g_trace_total = total;
    trace_saved = 1;
}

static uint8_t Trace_Write(uint32_t addr, const void *src, unsigned bytes)
{
    const uint8_t *p = src;
    for (unsigned i = 0; i < bytes; i += 2)
    {
        uint16_t v = p[i] | ((uint16_t)p[i+1] << 8);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr+i, v) != HAL_OK ||
            *(volatile uint16_t *)(addr+i) != v) return 0;
    }
    return 1;
}

static uint8_t Trace_Save(void)
{
    uint32_t total = g_trace_total, page_error;
    uint16_t crc = Trace_Crc(total, &trace, sizeof(trace)), magic = TRACE_MAGIC;
    FLASH_EraseInitTypeDef erase = {0};
    if (!total || line_running || (uint32_t)Load$$LR$$LR_IROM1$$Limit > TRACE_ADDR)
        return 0;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.PageAddress = TRACE_ADDR;
    erase.NbPages = (TRACE_END - TRACE_ADDR) / FLASH_PAGE_SIZE;
    if (HAL_FLASH_Unlock() != HAL_OK) return 0;
    /* 最后写有效标记，避免把中途断电的记录当作完整数据。 */
    uint8_t ok = HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK &&
        Trace_Write((uint32_t)&saved_trace->payload.data, &trace, sizeof(trace)) &&
        Trace_Write(TRACE_ADDR, &total, sizeof(total)) &&
        Trace_Write((uint32_t)&saved_trace->crc, &crc, sizeof(crc)) &&
        Trace_Write((uint32_t)&saved_trace->magic, &magic, sizeof(magic));
    HAL_FLASH_Lock();
    return ok;
}

/* 停车后按键2按时间顺序导出最近一轮记录，可重复发送。 */
static void Trace_Dump(void)
{
    uint32_t total = g_trace_total;
    unsigned capacity = legacy ? OLD_LEN : LC_TRACE_LEN;
    unsigned n = total < capacity ? total : capacity;
    printf("TRACE n=%u total=%lu\r\n", n, (unsigned long)total);
    printf("t,e,steer,p,d,v,l,r,cnt,state,S,mode\r\n");
    for (unsigned i = 0; i < n; i++)
    {
        uint32_t index = total - n + i;
        unsigned w = index % LC_TRACE_LEN;
        const LC_TraceRec_t *r = legacy ? &saved_trace->payload.old[index % OLD_LEN] :
                                         &trace.tail[index % LC_TRACE_DETAIL];
        unsigned bits = legacy ? r->sensors : trace.samples[w] & 31U;
        char sensors[LINE_SENSOR_NUM + 1];
        unsigned cnt = 0;
        for (int j = 0; j < LINE_SENSOR_NUM; j++)
        {
            sensors[j] = (bits & (1U << j)) ? '1' : '0';
            if (sensors[j] == '0') cnt++;
        }
        sensors[LINE_SENSOR_NUM] = '\0';
        uint32_t t = legacy ? LC_TICK_MS : trace.first_ms;
        t += index * LC_TICK_MS;
        if (!legacy && total - index > LC_TRACE_DETAIL)
        {
            unsigned mode = (trace.samples[w] >> 5) | (((trace.high[w/8] >> (w&7)) & 1U) << 3);
            /* Missing fields stay empty, never fabricate zero motor commands. */
            printf("%lu,,,,,,,,%u,,%s,%u\r\n", (unsigned long)t, cnt, sensors, mode);
        }
        else
        {
            t += (int16_t)(r->t - (uint16_t)t);
            printf("%lu,%d,%d,%d,%d,%d,%d,%d,%u,%u,%s,%u\r\n",
                   (unsigned long)t, (int)r->e, (r->l-r->r)/2, (int)r->p, (int)r->d,
                   (int)r->v, (int)r->l, (int)r->r, (unsigned)r->cnt,
                   (unsigned)r->state, sensors, (unsigned)r->mode);
        }
    }
    printf("TRACE END\r\n");
}
#endif

/* 圈末质量指标：调参的"裁决函数"。
 * 每次停车打印一行，单变量对比时只看这一行，不要靠眼睛看车。
 *   rms_e  偏差 RMS（x10）：摆动幅度，越小越贴线
 *   osc    e 过零次数：同样时间内摆了几下
 *   sat    转向打到内轮余量的拍数占比
 *   trim   自适应 trim（x100），不是 0 说明左右轮真的不对称
 *   str    直道段 steer 均值（x10），标定 LC_TRIM_X10 用：不为 0 就填进去
 *   odo    本圈虚拟里程，用来标定 LC_FINISH_MIN_ODO */
static void Print_LineScore(void)
{
    int n, rms, osc, sat, trim;

    Line_Score(&n, &rms, &osc, &sat, &trim);
    printf("SCORE n=%d rms_e=%d osc=%d sat=%d%% trim=%d str=%d odo=%lu mm\r\n",
           n, rms, osc, sat, trim, Line_StraightSteerX10(), (unsigned long)Line_OdoMm());
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint8_t key;                  /* 本周期扫描到的按键值，0 表示没按键 */
  uint32_t led_ui_tick = 0;     /* LED 状态界面上次刷新时间 */
  uint32_t param_msg_tick = 0;  /* "Saved!" 提示的显示时刻，0=未显示 */
  uint32_t line_slow_tick = 0;  /* 巡线界面调试行（状态/偏差/黑带）的刷新时刻 */
  uint32_t bt_ui_tick     = 0;  /* 蓝牙页状态行的刷新时刻 */
  char line_spaced[20];         /* "S: 1 1 0 1 1" 格式的传感器状态 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
#if LC_TRACE_ENABLE
  Trace_Load();
#endif
  Param_Load();                 /* 从 Flash 读回基础速度（无数据则用默认 40） */
  OLED_Init();                  /* OLED 初始化：软件 I2C，PB6=SCL，PB7=SDA */
  Refresh_Display();            /* 上电先显示主菜单 */
  UART_Start();                 /* 启动第一次串口接收中断 */
	
	LED_Force_Off();
  Motor_Init();                 /* 电机方向引脚 + TIM3 双路 PWM */
  Beep_Init();                  /* 蜂鸣器 PB8 */
  Line_Init();                  /* 5 路传感器 + 关闭 JTAG（PB3/PB4）*/
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
    key = Key_Scan();                      /* 1. 扫描按键（内部 20ms 消抖）*/

    if (key != 0)                          /* 2. 有按键才处理 */
    {
      if (sys_state == MENU_MAIN)
      {
        /* ---------- 主菜单：移动光标或进入子菜单 ---------- */
        if (key == 1)                       /* 按键1：光标上移（0 的上一个是 3）*/
        {
          menu_cursor = (menu_cursor + MENU_ITEMS - 1) % MENU_ITEMS;
          Refresh_Display();
        }
        else if (key == 2)                  /* 按键2：光标下移（3 的下一个是 0）*/
        {
          menu_cursor = (menu_cursor + 1) % MENU_ITEMS;
          Refresh_Display();
        }
        else if (key == 3)                  /* 按键3：进入光标选中的子菜单 */
        {
          switch (menu_cursor)
          {
            case 0: sys_state = MENU_LED;  break;
            case 1: sys_state = MENU_INFO; break;
            case 2: Motor_Stop();          /* 进巡线界面先确保电机停转 */
                    line_end_reason = 0;
                    Line_ControlReset(HAL_GetTick());   /* 清掉上一轮状态，别残留 FINISH */
                    sys_state = MODE_LINE; break;
            case 3: sys_state = MENU_EXT;  /* 进拓展子菜单，光标回到第一项 */
                    ext_cursor = 0;        break;
            default: sys_state = MENU_MAIN; break;
          }
          Refresh_Display();        /* LED 子菜单的 Refresh_Display 内部会显示状态 */
        }
      }
      else if (sys_state == MENU_EXT)
      {
        /* ---------- 拓展子菜单：1/2 移动光标，3 进入，4 返回主菜单 ---------- */
        if (key == 1)
        {
          ext_cursor = (ext_cursor + 1) % EXT_ITEMS;
          Refresh_Display();
        }
        else if (key == 2)
        {
          ext_cursor = (ext_cursor + EXT_ITEMS - 1) % EXT_ITEMS;
          Refresh_Display();
        }
        else if (key == 3)                       /* 按键3：进入选中的拓展项 */
        {
          if (ext_cursor == 0)
          {
            g_speed_edit = g_car_speed;
            sys_state = MENU_PARAM;
          }   /* Param Setting */
          else
          {
            Motor_Stop();
            if (UART_SetBaud(UART_BAUD_BT))
            {
              BT_Reset();
              sys_state = MENU_BT;
            }
            else
            {
              (void)UART_SetBaud(UART_BAUD_LINE);
              OLED_ShowString(0, 5, "BT UART ERROR");
              HAL_Delay(500);
            }
          }
          Refresh_Display();
        }
        else if (key == 4)                       /* 按键4：返回主菜单 */
        {
          sys_state = MENU_MAIN;
          Refresh_Display();
        }
      }
      else if (sys_state == MENU_LED)
      {
        /* ---------- LED 子菜单 ---------- */
        if (key == 1)
        {
          LED_Toggle_All();                 /* 常亮 / 常灭切换，并打断闪烁 */
        }
        else if (key == 2)
        {
          LED_Start_Blink();                /* 开始交替闪烁，重新计时 30 秒 */
        }
        else if (key == 4)
        {
          LED_Force_Off();                  /* 关灯、清除闪烁状态 */
          sys_state = MENU_MAIN;
          Refresh_Display();
        }
      }
      else if (sys_state == MODE_LINE)
      {
        /* ---------- 巡线子菜单 ---------- */
        if (key == 1 && line_running == 0)      /* 按键1：开始巡线 */
        {
          Beep_Once();                          /* 先鸣叫（阻塞 100ms），再起跑 */
#if LC_TRACE_ENABLE
          memset(&trace, 0, sizeof(trace));
          OLED_ShowString(0, 6, "Recording...    ");
          OLED_ShowString(0, 7, "4:Stop          ");
#endif
          /* 先复位、再放行中断控制：否则复位完成前的一个节拍会用到旧状态 */
          __disable_irq();
          line_start_tick  = HAL_GetTick();     /* 响完再计时，成绩不含蜂鸣器 */
          line_lap_ms      = 0;
          line_end_reason  = 0;
          line_event       = 0;
          Line_ControlReset(line_start_tick);   /* 状态机复位 */
#if LC_TRACE_ENABLE
          g_trace_total = 0;
          legacy = 0;
          trace_saved = trace_failed = 0;
#endif
          line_running     = 1;
          __enable_irq();
          line_ui_tick     = 0;                 /* 立即刷新界面 */
          line_slow_tick   = 0;
          printf("LINE START\r\n");
        }
#if LC_TRACE_ENABLE
        else if (key == 3 && !line_running && g_trace_total && !trace_saved)
        {
          OLED_ShowString(0, 6, "Saving...       ");
          trace_saved = Trace_Save();
          trace_failed = !trace_saved;
          line_slow_tick = 0;
        }
        else if (key == 2 && !line_running && g_trace_total)
        {
          OLED_ShowString(0, 6, "Sending...      ");
          Trace_Dump();
          OLED_ShowString(0, 6, "Sent. 2:Resend  ");
          line_slow_tick = HAL_GetTick();
        }
#endif
        else if (key == 4)
        {
          uint8_t was_running;

          /* 先关中断控制再停车：避免中断里刚算完的 Motor_Set 又把车开起来 */
          __disable_irq();
          was_running  = line_running;
          line_running = 0;
          __enable_irq();
          Motor_Stop();

          if (was_running)                      /* 中途手动停止，记录已用时 */
          {
            line_lap_ms = HAL_GetTick() - line_start_tick;
            printf("LINE ABORT: %lu ms\r\n", (unsigned long)line_lap_ms);
            Print_LineScore();
          }

          line_end_reason = was_running ? 3 : 0; /* 手动停不算完赛，但保留显示时间 */
          line_event      = 0;
#if LC_TRACE_ENABLE
          if (was_running)
          {
            line_ui_tick = line_slow_tick = 0;
          }
          else
#endif
          {
            sys_state = MENU_MAIN;
            Refresh_Display();
          }
        }
      }
      else if (sys_state == MENU_PARAM)
      {
        /* ---------- 参数设置：1/2 调速，3 保存，4 返回 ---------- */
        param_msg_tick = 0;                     /* 任何按键都先清掉 "Saved!" 提示 */

        /* 菜单只管"设定值"：0~100 全范围可按键调节，考核拓展部分要演示这个。
         * 巡线实际用的是 Line_BaseSpeed() 夹过的值（见 line.h 的 LC_SPEED_CAP），
         * 参数界面会同时显示 Set / Run 两个值，不会出现"看着 60 却只跑 40"的黑箱。 */
        if (key == 1)                           /* 按键1：+5，上限 100 */
        {
          if (g_speed_edit >= 95) g_speed_edit = 100;
          else                   g_speed_edit += 5;
          Refresh_Display();
        }
        else if (key == 2)                      /* 按键2：-5，下限 0 */
        {
          if (g_speed_edit <= 5) g_speed_edit = 0;
          else                  g_speed_edit -= 5;
          Refresh_Display();
        }
        else if (key == 3)                      /* 按键3：写入 Flash */
        {
          if (Param_Save(g_speed_edit))
          {
            g_car_speed = g_speed_edit;
            Refresh_Display();
            OLED_ShowString(0, 5, "Saved!         ");
            param_msg_tick = HAL_GetTick();
            printf("PARAM SAVE: %d\r\n", g_car_speed);
          }
          else
          {
            OLED_ShowString(0, 5, "Save FAIL!     ");
            printf("PARAM SAVE FAIL\r\n");
          }
        }
        else if (key == 4)                      /* 按键4：返回拓展菜单 */
        {
          g_speed_edit = g_car_speed;
          sys_state = MENU_EXT;
          Refresh_Display();
        }
      }
      else if (sys_state == MENU_BT)
      {
        /* ---------- 蓝牙控制：按键只负责退出，动作全部来自串口 ---------- */
        if (key == 4)
        {
          BT_Stop();
          if (!UART_SetBaud(UART_BAUD_LINE))
          {
            OLED_ShowString(0, 5, "UART ERROR");
            HAL_Delay(500);
          }
          sys_state = MENU_EXT;
          Refresh_Display();
        }
      }
      else
      {
        /* ---------- 其它子菜单：只响应返回键 ---------- */
        if (key == 4)
        {
          sys_state = MENU_MAIN;
          Refresh_Display();
        }
      }
    }

    /* 3. 串口任务："111" 修改 var_a，"GET A" 返回 var_a，其余交给蓝牙解析 */
    UART_Task();

    /* 3b. 蓝牙遥控任务：链路超时自动停车 / 离开菜单兜底停车
     *     必须放在 UART_Task 之后：先处理完新指令，再判断链路是否还活着。 */
    BT_Task();

    /* 3c. 蓝牙页每 150ms 刷一次状态行（只在本菜单内，不影响其它界面） */
    if (sys_state == MENU_BT && (HAL_GetTick() - bt_ui_tick) >= 150)
    {
      bt_ui_tick = HAL_GetTick();
      Refresh_BT_Status();
    }

    /* 4. var_a 被修改且正在信息界面时，刷新屏幕 */
    if (uart_refresh_flag)
    {
      uart_refresh_flag = 0;
      if (sys_state == MENU_INFO)
      {
        Refresh_Display();
      }
    }

    /* 5. LED 闪烁计时任务：每个循环都调用，内部非阻塞 */
    LED_Task();

    /* 6. LED 子菜单：按键后立即刷新，闪烁期间每 200ms 刷新一次 */
    if (sys_state == MENU_LED &&
        (key != 0 || (HAL_GetTick() - led_ui_tick) >= 200))
    {
      led_ui_tick = HAL_GetTick();
      Refresh_LED_Status();
    }
		
    /* 6b. 参数页的 "Saved!" 提示显示 800ms 后自动消失 */
    if (sys_state == MENU_PARAM && param_msg_tick != 0 &&
        (HAL_GetTick() - param_msg_tick) >= 800)
    {
      param_msg_tick = 0;
      Refresh_Display();
    }

    /* 7. 巡线任务：10ms 采样控制，100ms 刷新显示 */
    if (sys_state == MODE_LINE)
    {
      /* 控制（采样 + PID + 差速输出）已经在 SysTick 中断里执行，
       * 主循环这里只处理"慢"动作：结束事件、日志、显示。 */
      /* --- 结束事件：由中断置位，这里只做蜂鸣、打印、刷屏 --- */
      if (line_event)
      {
        uint8_t ev = line_event;

        line_event     = 0;
        line_ui_tick   = 0;
        line_slow_tick = 0;                      /* 立即刷新最终画面 */
        Beep_Once();
        printf("LINE END: %s %lu ms\r\n",
               (ev == 1) ? "FINISH" : "LOST",
               (unsigned long)line_lap_ms);
        Print_LineScore();
      }

      /* --- 运行日志：控制已在中断里，打印只占主循环，不再影响控制节拍 --- */
#if LC_LOG_ENABLE
      if (line_running &&
          (HAL_GetTick() - line_log_tick) >= LC_LOG_PERIOD_MS)
      {
        line_log_tick = HAL_GetTick();
        printf("e%d c%d s%d st%d\r\n",
               (int)g_line_snap_e, (int)g_line_snap_cnt,
               (int)g_line_snap_steer, (int)g_line_snap_state);
      }
#endif
#if LC_BLACK_LOG
      if (g_line_black_evt)
      {
        g_line_black_evt = 0;
        printf("B%lu\r\n", (unsigned long)g_line_black_ms);
      }
#endif

      /* --- 计时行：跑圈中 1000ms 刷一次，停车后 100ms ---
       * OLED 走软件 I2C，一行 16 个字符约 6ms。跑圈中每刷一次就推后
       * 一个 10ms 控制节拍 —— 这是周期性的相位扰动，会把 PID 激出拍频。
       * 跑圈中降到 1s，把这条干扰压到 0.6% 以下。 */
      if ((HAL_GetTick() - line_ui_tick) >= (line_running ? 1000UL : 100UL))
      {
        char buf[24];
        uint32_t now, ms;

        line_ui_tick = HAL_GetTick();
        now = line_ui_tick;

        if (line_running)
        {
          /* 跑圈中：实时累加显示已用时间（整数毫秒换算，不依赖浮点 printf） */
          ms = now - line_start_tick;
          sprintf(buf, "Time: %lu.%lu s",
                  (unsigned long)(ms / 1000), (unsigned long)((ms % 1000) / 100));
          Line_PadDisplay(buf);
        }
        else if (line_end_reason == 1)          /* 正常到达终点 */
        {
          sprintf(buf, "Last: %lu.%lu s",
                  (unsigned long)(line_lap_ms / 1000),
                  (unsigned long)((line_lap_ms % 1000) / 100));
          Line_PadDisplay(buf);
        }
        else if (line_end_reason == 2)          /* 找线超时：不算成绩，仍显示总用时和原因 */
        {
          sprintf(buf, "T:%lu.%lu s %s",
                  (unsigned long)(line_lap_ms / 1000),
                  (unsigned long)((line_lap_ms % 1000) / 100),
                  Line_StopReason());
          Line_PadDisplay(buf);
        }
        else if (line_end_reason == 3)          /* 行驶中手动停车：显示已运行总用时 */
        {
          sprintf(buf, "T:%lu.%lu s Manual",
                  (unsigned long)(line_lap_ms / 1000),
                  (unsigned long)((line_lap_ms % 1000) / 100));
          Line_PadDisplay(buf);
        }
        else
        {
          sprintf(buf, "Ready.          ");
        }
        OLED_ShowString(0, 1, buf);

        /* --- 300ms：标题、传感器、状态、偏差、黑带时长 ---
         * !! 只在停车状态下刷新 !!
         * 跑圈中刷新是致命干扰：这里一次要刷 5 行（标题 + S + St + Err + Blk），
         * 软件 I2C 每行约 6ms，合计 25~30ms。控制节拍是 10ms，
         * 等于每 300ms 就凭空丢掉 2~3 个控制周期 —— 车会规律性地
         * "迟钝一下再猛修一下"，和 PID 形成拍频，现场看就是车在抖。
         * 停车状态下刷新没有这个代价，而且正好用来静态观察传感器方向。
         */
        /* --- 300ms：OLED 调试行（仅停车时刷） ---
         * 串口日志默认关闭（LINE_DEBUG_LOG=0）；排查时临时改成 1，
         * 打开后一行 30 字符在 115200 下约 2.6ms，会占少量控制时间。
         * OLED 则必须只在停车时刷：这里一次刷 5 行（标题 + S + St + Err + Blk），
         * 软件 I2C 每行约 6ms，合计 25~30ms。控制节拍只有 10ms，
         * 等于每 300ms 就凭空丢掉 2~3 个控制周期 —— 车会规律性地
         * "迟钝一下再猛修一下"，和 PID 形成拍频，现场看就是车在抖。
         * 停车时刷新没有这个代价，而且正好用来静态核对传感器方向。
         */
        if (!line_running && (now - line_slow_tick) >= 300)
        {
          const char *s;
          int e, ae;

          line_slow_tick = now;
          s = Line_ReadSensors();

          sprintf(line_spaced, "S: %c %c %c %c %c",
                  s[0], s[1], s[2], s[3], s[4]);

#if LINE_DEBUG_LOG
          printf("%s St:%d E:%d Blk:%lu\r\n",
                 line_spaced, (int)Line_ControlState(),
                 Line_ControlErr(),
                 (unsigned long)Line_ControlBlackMs(now));
#endif

          if (!line_running)
          {
#if LC_TRACE_ENABLE
            OLED_ShowString(0, 0, "= C1 FLASH 120s=");
#else
            OLED_ShowString(0, 0, "=== LINE C1 === ");
#endif
            OLED_ShowString(0, 2, line_spaced);

            switch (Line_ControlState())
            {
              case LC_NORMAL: OLED_ShowString(0, 3, "St: NORMAL     "); break;
              case LC_LOST:   OLED_ShowString(0, 3, "St: LOST       "); break;
              case LC_FINISH: OLED_ShowString(0, 3, "St: FINISH     "); break;
              default:        OLED_ShowString(0, 3, "St: GIVEUP     "); break;
            }

            e  = Line_ControlErr();
            ae = (e < 0) ? -e : e;
            if (line_end_reason == 2 && Line_StopWhiteMs() > 0)
              sprintf(buf, "E:%+3d Pre:%c%c%c%c%c ", e, line_pre[0], line_pre[1],
                      line_pre[2], line_pre[3], line_pre[4]);
            else
              sprintf(buf, "Err:%c%-2d         ", (e < 0) ? '-' : '+', ae);
            OLED_ShowString(0, 4, buf);

            if (line_end_reason == 2)
              sprintf(buf, "White:%3lu ms    ", (unsigned long)Line_StopWhiteMs());
            else
              sprintf(buf, "Blk:%lu ms      ", (unsigned long)Line_ControlBlackMs(now));
            OLED_ShowString(0, 5, buf);

#if LC_TRACE_ENABLE
            if (g_trace_total)
            {
              unsigned cap = legacy ? OLD_LEN : LC_TRACE_LEN;
              unsigned n = g_trace_total < cap ? (unsigned)g_trace_total : cap;
              if (trace_saved) sprintf(buf, "Saved:%5u 2:TX", n);
              else if (trace_failed) sprintf(buf, "Fail 3:Redo 2:TX");
              else sprintf(buf, "%5u 3:Save 2:TX", n);
              OLED_ShowString(0, 6, buf);
            }
            else
              OLED_ShowString(0, 6, "RAM:  0         ");
#endif
            OLED_ShowString(0, 7, "1:Start 4:Back  ");
          }
        }
      }
    }

    HAL_Delay(2);          /* 主循环让出 CPU；控制节拍由 SysTick 的 10ms 标志保证 */
		
  /* USER CODE END 3 */
}
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 99;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = UART_BAUD_LINE;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /* PB8 蜂鸣器为低电平触发：先写高电平，确保一上电绝对不响 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_SET);

  /*Configure GPIO pins : PA0 PA1 PA2 PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB3 PB4
                           PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB14 PB15 电机方向控制 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB8 蜂鸣器，单独初始化，推挽输出，默认高电平（不响） */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   /* 配置完再确认一次高电平 */

  /*Configure GPIO pins : PB6 PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* PA5：LED2，推挽输出，初始低电平（灭） */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /* PA0~PA3：四个按键，输入 + 内部上拉（按下为低电平） */
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
