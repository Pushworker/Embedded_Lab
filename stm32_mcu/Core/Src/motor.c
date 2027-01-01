#include "motor.h"
#include "lpf.h"

#define AIN1_Port GPIOA
#define AIN1_Pin  GPIO_PIN_7
#define AIN2_Port GPIOB
#define AIN2_Pin  GPIO_PIN_0
#define STBY_Port GPIOB
#define STBY_Pin  GPIO_PIN_1

static uint8_t current_dir = 0;          /* 0停 1正 2反 */
static uint8_t last_drive_dir = 0;
static uint32_t reverse_hold_until = 0;

static LpfInt_t pwm_lpf;
static uint8_t pwm_lpf_ready = 0;

void Motor_Init(void)
{
  HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STBY_Port, STBY_Pin, GPIO_PIN_SET);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);

  current_dir = 0;
  last_drive_dir = 0;
  reverse_hold_until = 0;
  Lpf_Init(&pwm_lpf, 0);
  pwm_lpf_ready = 0;
}

void Motor_Drive(uint8_t dir, uint8_t speed)
{
  if (speed > 100U) speed = 100U;

  if (dir == 0U || speed == 0U)
  {
    Motor_Stop();
    return;
  }

  uint32_t now = HAL_GetTick();

  /* 反向死区：先关断 20ms，再允许反向 */
  if (last_drive_dir != 0U && last_drive_dir != dir)
  {
    HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
    reverse_hold_until = now + 20U;
    last_drive_dir = 0U;
    current_dir = 0U;
    pwm_lpf_ready = 0U;
    return;
  }

  if (last_drive_dir == 0U && reverse_hold_until != 0U)
  {
    if ((int32_t)(now - reverse_hold_until) < 0)
    {
      return;
    }
    reverse_hold_until = 0U;
  }

  HAL_GPIO_WritePin(STBY_Port, STBY_Pin, GPIO_PIN_SET);

  if (dir == 1U)
  {
    HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(AIN1_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_Port, AIN2_Pin, GPIO_PIN_SET);
  }

  current_dir = dir;
  last_drive_dir = dir;

  /* 用一阶低通平滑 PWM 指令，Q8: 128 约等于 alpha=0.5 */
  if (pwm_lpf_ready == 0U)
  {
    Lpf_Init(&pwm_lpf, (int32_t)speed);
    pwm_lpf_ready = 1U;
  }
  int32_t pwm_out = Lpf_Update(&pwm_lpf, (int32_t)speed, 128U);
  if (pwm_out < 0) pwm_out = 0;
  if (pwm_out > 100) pwm_out = 100;

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)pwm_out);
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
  last_drive_dir = 0;
  reverse_hold_until = 0;
  Lpf_Init(&pwm_lpf, 0);
  pwm_lpf_ready = 0;
}