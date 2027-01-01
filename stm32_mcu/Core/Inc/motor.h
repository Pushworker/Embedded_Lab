#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"
#include "tim.h"

void Motor_Init(void);
void Motor_Forward(uint8_t speed);
void Motor_Reverse(uint8_t speed);
void Motor_Stop(void);

/* 新增：dir: 0 停止，1 正转(开)，2 反转(关)；speed: 0~100 */
void Motor_Drive(uint8_t dir, uint8_t speed);

#endif