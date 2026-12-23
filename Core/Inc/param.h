#ifndef __PARAM_H
#define __PARAM_H

#include "app.h"

/* 参数写入 Flash：成功返回 1，失败返回 0 */
extern uint8_t g_speed_edit;
uint8_t Param_Save(uint8_t speed);

/* 上电时从 Flash 读回参数；全新芯片则使用默认值 */
void Param_Load(void);

#endif
