#include "motor.h"

#define AIN1_Port GPIOA
#define AIN1_Pin  GPIO_PIN_7

#define AIN2_Port GPIOB
#define AIN2_Pin  GPIO_PIN_0

#define STBY_Port GPIOB
#define STBY_Pin  GPIO_PIN_1

static uint8_t current_dir = 0; /* 0停 1正 2反 */

void Motor_Init(void)
{
  HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STBY_Port, STBY_Pin, GPIO_PIN_SET);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
  current_dir = 0;
}

void Motor_Drive(uint8_t dir, uint8_t speed)
{
  if (speed > 100U) speed = 100U;

  if (dir == 0U || speed == 0U)
  {
    Motor_Stop();
    return;
  }

  HAL_GPIO_WritePin(STBY_Port, STBY_Pin, GPIO_PIN_SET);

  if (dir == 1U)
  {
    HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
    current_dir = 1;
  }
  else
  {
    HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_SET);
    current_dir = 2;
  }

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, speed);
}

void Motor_Forward(uint8_t speed)
{
  Motor_Drive(1U, speed);
}

void Motor_Reverse(uint8_t speed)
{
  Motor_Drive(2U, speed);
}

void Motor_Stop(void)
{
  HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
  HAL_GPIO_WritePin(STBY_Port, STBY_Pin, GPIO_PIN_RESET);
  current_dir = 0;
}