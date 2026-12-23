#include "param.h"
#include "motor.h"

/* STM32F103C8T6：Flash 64KB，1KB 一页，最后一页起始地址 0x0800FC00 */
#define PARAM_FLASH_ADDR   0x0800FC00U

/*
 * 保存基础速度到 Flash 最后一页。
 * 注意 F1 的 FLASH_EraseInitTypeDef 成员是 TypeErase/Banks/PageAddress/NbPages，
 * 与 F4 的写法不同，写错会擦错页或直接失败。
 */
uint8_t g_speed_edit;

uint8_t Param_Save(uint8_t speed)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t page_error = 0;
    uint16_t value      = (uint16_t)speed;
    uint8_t  ok         = 0;

    /* 值没变就不用擦写：Flash 每页擦写寿命有限，
     * 连续按 3 保存同一个速度没必要把这一页耗掉。 */
    if (*(volatile uint16_t *)PARAM_FLASH_ADDR == value)
        return 1;

    if (HAL_FLASH_Unlock() != HAL_OK) return 0;

    erase.TypeErase   = FLASH_TYPEERASE_PAGES;
    erase.Banks       = FLASH_BANK_1;
    erase.PageAddress = PARAM_FLASH_ADDR;
    erase.NbPages     = 1;

    if (HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK)
    {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
                              PARAM_FLASH_ADDR, value) == HAL_OK)
        {
            /* 回读校验，确认真的写进去了 */
            if (*(volatile uint16_t *)PARAM_FLASH_ADDR == value)
                ok = 1;
        }
    }

    HAL_FLASH_Lock();
    return ok;
}

/*
 * 上电读回参数：
 *   0xFFFF = 擦除态（全新芯片），用默认值
 *   >100 的脏数据也回落到默认值
 *   0~100 全部接受 —— 菜单能设到多少，上电就该回读多少，否则"按键改了存不住"。
 *   速度设成 0 不会让车"坏掉"：巡线用的是 Line_BaseSpeed()，
 *   它会夹到 [LC_SPEED_MIN, LC_SPEED_CAP]，0 会被兜到最小巡线速度。
 */
void Param_Load(void)
{
    uint16_t value = *(volatile uint16_t *)PARAM_FLASH_ADDR;

    if (value == 0xFFFF || value > 100)
        g_car_speed = CAR_SPEED_DEFAULT;
    else
        g_car_speed = (uint8_t)value;
}
