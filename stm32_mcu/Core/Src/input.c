#include "input.h"

/* 简单消抖计数，每 10ms 调一次 Input_Update() */
static uint8_t cnt_open_limit = 0;
static uint8_t cnt_close_limit = 0;
static uint8_t cnt_key_open = 0;
static uint8_t cnt_key_close = 0;
static uint8_t cnt_key_stop = 0;

static uint8_t st_open_limit = 0;
static uint8_t st_close_limit = 0;
static uint8_t st_key_open = 0;
static uint8_t st_key_close = 0;
static uint8_t st_key_stop = 0;

/* 读取引脚：低电平=触发/按下 */
static uint8_t raw_open_limit(void)
{
  return (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET) ? 1 : 0;
}

static uint8_t raw_close_limit(void)
{
  return (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_RESET) ? 1 : 0;
}

static uint8_t raw_key_open(void)
{
  return (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET) ? 1 : 0;
}

static uint8_t raw_key_close(void)
{
  return (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET) ? 1 : 0;
}

static uint8_t raw_key_stop(void)
{
  return (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET) ? 1 : 0;
}

/* 每 10ms 调用一次：连续 3 次相同才确认，约 30ms 消抖 */
void Input_Update(void)
{
  uint8_t r;

  r = raw_open_limit();
  if (r == 0) { cnt_open_limit = 0; st_open_limit = 0; }
  else if (++cnt_open_limit >= 3) { st_open_limit = 1; }

  r = raw_close_limit();
  if (r == 0) { cnt_close_limit = 0; st_close_limit = 0; }
  else if (++cnt_close_limit >= 3) { st_close_limit = 1; }

  r = raw_key_open();
  if (r == 0) { cnt_key_open = 0; st_key_open = 0; }
  else if (++cnt_key_open >= 3) { st_key_open = 1; }

  r = raw_key_close();
  if (r == 0) { cnt_key_close = 0; st_key_close = 0; }
  else if (++cnt_key_close >= 3) { st_key_close = 1; }

  r = raw_key_stop();
  if (r == 0) { cnt_key_stop = 0; st_key_stop = 0; }
  else if (++cnt_key_stop >= 3) { st_key_stop = 1; }
}

uint8_t Input_LimitOpen(void)  { return st_open_limit; }
uint8_t Input_LimitClose(void) { return st_close_limit; }
uint8_t Input_KeyOpen(void)    { return st_key_open; }
uint8_t Input_KeyClose(void)   { return st_key_close; }
uint8_t Input_KeyStop(void)    { return st_key_stop; }