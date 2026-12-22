#include "motor.h"

#define AIN1_Pin   GPIO_PIN_7
#define AIN1_Port  GPIOA

#define AIN2_Pin   GPIO_PIN_0
#define AIN2_Port  GPIOB

#define STBY_Pin   GPIO_PIN_1
#define STBY_Port  GPIOB

static uint8_t current_dir = 0; /* 0停 1正 2反 */

void Motor_Init(void)
{
  /* 先停，再使能 TB6612 */
  HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STBY_Port, STBY_Pin, GPIO_PIN_SET);

  /* 启动 TIM3 CH1 PWM，初始占空比 0 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);

  current_dir = 0;
}

void Motor_Forward(uint8_t speed)
{
  if (speed > 100) speed = 100;

  /* 换向前先停一下，保护驱动和电机 */
  if (current_dir == 2)
  {
    Motor_Stop();
    HAL_Delay(150);
  }

  HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, speed);
  current_dir = 1;
}

void Motor_Reverse(uint8_t speed)
{
  if (speed > 100) speed = 100;

  if (current_dir == 1)
  {
    Motor_Stop();
    HAL_Delay(150);
  }

  HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, speed);
  current_dir = 2;
}

void Motor_Stop(void)
{
  HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
  current_dir = 0;
}