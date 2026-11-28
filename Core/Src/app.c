#include "app.h"
#include "oled.h"
#include "led.h"
#include "motor.h"
#include "uart.h"   /* BT_GetState / BT_StateName / BT_LastCmd：蓝牙页状态显示 */
#include "line.h"   /* Line_RunSpeed：参数页显示巡线实跑速度 */

/* ================= 个人信息（改成你自己的） ================= */
#define STUDENT_NAME  "NieJiaying"       /* 姓名拼音 */
#define STUDENT_ID    "32602143"     /* 学号     */

/* ================= 全局变量定义 ================= */
System_State_t sys_state   = MENU_MAIN;   /* 上电默认进入主菜单 */
uint8_t        menu_cursor = 0;           /* 光标默认在第 0 行   */
uint8_t        ext_cursor  = 0;           /* 拓展子菜单光标默认第 0 行 */
volatile int            var_a       = 0;           /* 变量 a，上电初始值为 0 */

/*
 * 四个菜单项，顺序必须和 menu_cursor 的 0~3 对应。
 * 注意：SSD1306 这里用的是 6x8 的 ASCII 字库，无法显示中文，
 *       所以菜单项用英文；以后想显示中文需要另外加中文点阵字库。
 */
const char *menu_names[MENU_ITEMS] = {
    "LED Control",
    "Information",
    "Line Follow",
    "Extension"
};

/* 拓展（Extension）子菜单的两项，顺序对应 ext_cursor 的 0~1 */
const char *ext_names[EXT_ITEMS] = {
    "Param Setting",
    "BT Control"
};

/* 拿到当前子菜单的名字，只给本文件内部用 */
static const char *Get_State_Name(System_State_t state)
{
    switch (state)
    {
        case MENU_LED:   return "LED Control";
        case MENU_INFO:  return "Information";
        case MODE_LINE:  return "Line Follow";
        case MENU_PARAM: return "Param Setting";
        case MENU_EXT:   return "Extension";
        case MENU_BT:    return "BT Control";
        default:         return "Main Menu";
    }
}

/* ================= LED 子菜单实时状态显示 =================
 * 用固定宽度字符串，避免覆盖时残留旧字符
 * 每行最多 21 个字符（128 / 6）
 * ========================================================== */
void Refresh_LED_Status(void)
{
    LED_Status_t st;
    char line[24];

    if (sys_state != MENU_LED)
        return;

    LED_GetStatus(&st);

    /* 第 4 页：两个 LED 的亮灭状态，如 "LED1:ON  LED2:OFF" */
    sprintf(line, "LED1:%-3s LED2:%-3s",
            st.led1_on ? "ON" : "OFF",
            st.led2_on ? "ON" : "OFF");
    OLED_ShowString(0, 4, line);

    /* 第 6 页：模式 / 闪烁剩余秒数 */
    if (st.mode == LED_MODE_BLINK)
        sprintf(line, "BLINK LEFT:%2lus ", (unsigned long)st.remain_sec);
    else if (st.mode == LED_MODE_ON)
        sprintf(line, "MODE: ON       ");
    else
        sprintf(line, "MODE: OFF      ");
    OLED_ShowString(0, 6, line);
}

/* ================= 蓝牙页实时状态 =================
 * 只刷 2~4 行，不清屏 —— 每 150ms 调一次也不会闪。
 * 这三行内容和串口回传的 "BT: xxx" 是同一份数据，
 * 考官看屏幕、看上位机，两边都对得上。
 * ================================================== */
void Refresh_BT_Status(void)
{
    char       line[24];
    char       cmd;
    BT_State_t st;

    if (sys_state != MENU_BT)
        return;

    st  = BT_GetState();
    cmd = BT_LastCmd();

    sprintf(line, "Cmd: %c        ", (cmd == 0) ? '-' : cmd);
    OLED_ShowString(0, 2, line);

    sprintf(line, "St : %-5s ", BT_StateName(st));
    OLED_ShowString(0, 3, line);

    /* 显示"真在跑的速度"，不是参数页里那个设定值。
     * 参数页可以设到 100，但巡线上限 LC_SPEED_CAP=50、遥控还有下限，
     * 显示 100 而车按 50 跑，考官一对就穿帮。
     * 设定值和实跑值不一样时，把设定值标在括号里，两个都交代清楚。 */
    if ((int)g_car_speed == BT_GetSpeed())
        sprintf(line, "Spd: %d        ", BT_GetSpeed());
    else
        sprintf(line, "Spd:%d(set%d)", BT_GetSpeed(), g_car_speed);
    OLED_ShowString(0, 4, line);

    /* 第 5 页：实际下发的 PWM 占空比 + 串口错误数。
     * "发 F 没反应"时，这一行能立刻区分"软件根本没输出"和"输出了但车不动"。 */
    if (g_uart_err_cnt)
        sprintf(line, "PWM:%d Ue:%lu",
                Motor_DutyOf(BT_GetOut()), (unsigned long)g_uart_err_cnt);
    else
        sprintf(line, "PWM:%d", Motor_DutyOf(BT_GetOut()));
    OLED_ShowString(0, 5, line);
}

/* ================= OLED 刷新界面 ================= */
void Refresh_Display(void)
{
    uint8_t i;

    OLED_Clear();          /* 先清屏，再重新画 */

    if (sys_state == MENU_MAIN)
    {
        /* 第 0 页：标题 */
        OLED_ShowString(24, 0, "==== MENU ====");

        /* 第 2~5 页：四个菜单项，光标行前面显示 "->" */
        for (i = 0; i < MENU_ITEMS; i++)
        {
            if (i == menu_cursor)
                OLED_ShowString(0, i + 2, "->");   /* 当前选中 */
            else
                OLED_ShowString(0, i + 2, "  ");   /* 未选中   */

            OLED_ShowString(18, i + 2, menu_names[i]);
        }

        /* 第 7 页：操作提示 */
        OLED_ShowString(0, 7, "1/2 Move 3 OK");
    }
    else if (sys_state == MENU_EXT)
    {
        /* 拓展子菜单：光标行前面显示 "->" */
        OLED_ShowString(0, 0, "== EXT MENU ==");

        for (i = 0; i < EXT_ITEMS; i++)
        {
            if (i == ext_cursor)
                OLED_ShowString(0, i + 1, "->");   /* 当前选中 */
            else
                OLED_ShowString(0, i + 1, "  ");   /* 未选中   */

            OLED_ShowString(18, i + 1, ext_names[i]);
        }

        OLED_ShowString(0, 7, "1/2 Move 3 OK 4 Back");
    }
    else if (sys_state == MENU_LED)
    {
        /* LED 子菜单：标题 + 操作提示 + 实时状态 */
        OLED_ShowString(0, 0, "==== LED ====");
        OLED_ShowString(0, 1, "1:ON/OFF 2:BLINK");
        OLED_ShowString(0, 2, "4:Back");
        Refresh_LED_Status();          /* 立即显示当前 LED 状态 */
    }
    else if (sys_state == MENU_INFO)
    {
        char buf[24];

        /* 信息显示子菜单：标题 + 三行信息 */
        OLED_ShowString(0, 0, "==== INFO ====");

        OLED_ShowString(0, 2, "Name: " STUDENT_NAME);
        OLED_ShowString(0, 3, "ID: " STUDENT_ID);

        /* 用 sprintf 把变量 a 的数字转成字符串，再显示 */
        sprintf(buf, "Var a: %-6d", var_a);
        OLED_ShowString(0, 4, buf);

        OLED_ShowString(0, 7, "4:Back");
    }
    else if (sys_state == MODE_LINE)
    {
        /* 巡线界面：未启动时的初始画面，运行后由 main.c 每 100ms 刷新 */
        OLED_ShowString(0, 0, "==== LINE ====");
        OLED_ShowString(0, 1, "1:Start");
        OLED_ShowString(0, 2, "S: 1 1 1 1 1");
        OLED_ShowString(0, 7, "4:Back");
    }
    else if (sys_state == MENU_PARAM)
    {
        char buf[24];

        /* 参数设置界面：显示当前基础速度 + 按键说明 */
        OLED_ShowString(0, 0, "==== PARAM ====");
        if ((int)g_car_speed == Line_RunSpeed())
            sprintf(buf, "Speed: %d     ", g_car_speed);
        else
            sprintf(buf, "Set:%d Run:%d ", g_car_speed, Line_RunSpeed());
        OLED_ShowString(0, 2, buf);
        OLED_ShowString(0, 4, "1:+5   2:-5");
        OLED_ShowString(0, 6, "3:Save 4:Back");
    }
    else if (sys_state == MENU_BT)
    {
        /* 蓝牙控制界面：固定提示 + 实时状态（状态由 Refresh_BT_Status 刷） */
        OLED_ShowString(0, 0, "==== BT ====");
        OLED_ShowString(0, 6, "F/B/L/R/S  Q:Ask");
        OLED_ShowString(0, 7, "4:Back");
        Refresh_BT_Status();          /* 立即显示当前状态 */
    }
    else
    {
        /* 其它子菜单：标题 + 子菜单名称 + 返回提示 */
        OLED_ShowString(0, 0, "==== SUBMENU ====");
        OLED_ShowString(0, 2, Get_State_Name(sys_state));
        OLED_ShowString(0, 4, "4: Back to Menu");
    }
}
