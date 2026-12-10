#ifndef __ADC_H
#define __ADC_H
#include "app.h"

uint16_t ADC_Read(void);   /* 读一路 ADC */
void     ADC_Task(void);   /* 采集 + 统计 + 报警 */

#endif