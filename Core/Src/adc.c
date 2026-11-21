#include "adc.h"

uint16_t ADC_Read(void)
{
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);   /* 最多等 10ms */
    return HAL_ADC_GetValue(&hadc1);
}

void ADC_Task(void)
{
    static uint16_t max = 0, min = 65535, sum = 0, cnt = 0;
    uint16_t v = ADC_Read();
    adc_value = v;

    if (v > max) max = v;   /* 更新最大值 */
    if (v < min) min = v;   /* 更新最小值 */
    sum += v;
    cnt++;

    /* 超阈值报警：点蜂鸣器 / LED */
    if (v > g_param.thd)
        HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_SET);
    else
        HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_RESET);

    printf("max=%d min=%d avg=%d\r\n", max, min, sum / cnt);
}