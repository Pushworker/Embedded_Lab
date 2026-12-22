#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"
#include "tim.h"

void Motor_Init(void);
void Motor_Forward(uint8_t speed);  /* 0~100 */
void Motor_Reverse(uint8_t speed);  /* 0~100 */
void Motor_Stop(void);

#endif