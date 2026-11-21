#include "param.h"

#define FLASH_ADDR 0x0800F800   /* 最后一页地址，按你的芯片容量改 */

void Param_Save(void)
{
    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef e = { FLASH_TYPEERASE_PAGES, FLASH_ADDR, 1, FLASH_VOLTAGE_RANGE_3 };
    uint32_t PageError = 0;
    HAL_FLASHEx_Erase(&e, &PageError);                    /* 先擦整页 */

    HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, FLASH_ADDR, g_param.thd);  /* 写阈值 */
    /* 其余参数（speed / kp / kd）可按同样方式写到相邻地址 */

    HAL_FLASH_Lock();
}

void Param_Load(void)
{
    uint16_t thd = *(__IO uint16_t*)FLASH_ADDR;
    if (thd != 0xFFFF && thd < 4096)   /* 0xFFFF 表示从未写过（擦除态），跳过 */
        g_param.thd = thd;
}