#ifndef __INPUT_H
#define __INPUT_H

#include "main.h"

/* 限位状态：1=触发，0=未触发 */
uint8_t Input_LimitOpen(void);
uint8_t Input_LimitClose(void);

/* 按键读取（简单消抖后返回：1=按下，0=松开） */
uint8_t Input_KeyOpen(void);
uint8_t Input_KeyClose(void);
uint8_t Input_KeyStop(void);

/* 周期调用，用于按键/限位消抖，比如每 10ms 调一次 */
void Input_Update(void);

#endif