#include "curtain.h"
#include "motor.h"
#include "input.h"

#define CURTAIN_SPEED        60U
#define CURTAIN_TIMEOUT_MS 15000U

static CurtainState curtain_state = CURTAIN_STOPPED;
static uint32_t run_start_tick = 0;

/* 按键边沿检测，避免长按重复触发 */
static uint8_t last_key_open = 0;
static uint8_t last_key_close = 0;
static uint8_t last_key_stop = 0;

void Curtain_Init(void)
{
  curtain_state = CURTAIN_STOPPED;
  Motor_Stop();
}

void Curtain_Open(void)
{
  /* 已经全开，不动作 */
  if (Input_LimitOpen())
  {
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
    return;
  }

  Motor_Forward(CURTAIN_SPEED);
  curtain_state = CURTAIN_OPENING;
  run_start_tick = HAL_GetTick();
}

void Curtain_Close(void)
{
  /* 已经全关，不动作 */
  if (Input_LimitClose())
  {
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
    return;
  }

  Motor_Reverse(CURTAIN_SPEED);
  curtain_state = CURTAIN_CLOSING;
  run_start_tick = HAL_GetTick();
}

void Curtain_Stop(void)
{
  Motor_Stop();
  curtain_state = CURTAIN_STOPPED;
}

CurtainState Curtain_GetState(void)
{
  return curtain_state;
}

void Curtain_Update(void)
{
  uint32_t now = HAL_GetTick();

  /* 按键边沿检测：按下瞬间触发一次 */
  uint8_t k_open = Input_KeyOpen();
  uint8_t k_close = Input_KeyClose();
  uint8_t k_stop = Input_KeyStop();

  if (k_open && !last_key_open)   Curtain_Open();
  if (k_close && !last_key_close) Curtain_Close();
  if (k_stop && !last_key_stop)   Curtain_Stop();

  last_key_open = k_open;
  last_key_close = k_close;
  last_key_stop = k_stop;

  /* 限位保护 */
  if (curtain_state == CURTAIN_OPENING && Input_LimitOpen())
  {
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
  }
  else if (curtain_state == CURTAIN_CLOSING && Input_LimitClose())
  {
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
  }

  /* 超时保护：运行太久没碰到限位就停并报故障 */
  if ((curtain_state == CURTAIN_OPENING || curtain_state == CURTAIN_CLOSING) &&
      (now - run_start_tick >= CURTAIN_TIMEOUT_MS))
  {
    Motor_Stop();
    curtain_state = CURTAIN_FAULT;
  }
}