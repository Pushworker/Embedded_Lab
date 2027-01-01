#include "uart_comm.h"
#include "protocol.h"
#include "curtain.h"
#include "motor.h"
#include "usart.h"

typedef enum
{
  WAIT_HEAD = 0,
  WAIT_CMD,
  WAIT_DATA,
  WAIT_CHECK,
  WAIT_TAIL
} ParseState;

static ParseState parse_state = WAIT_HEAD;
static volatile uint8_t rx_byte = 0;
static uint8_t rx_cmd = 0;
static uint8_t rx_data = 0;

static volatile uint8_t query_flag = 0;
static uint32_t last_report_tick = 0;

static void UartComm_SendFrame(uint8_t cmd, uint8_t data)
{
  uint8_t frame[5];
  uint32_t timeout;

  frame[0] = FRAME_HEAD;
  frame[1] = cmd;
  frame[2] = data;
  frame[3] = CALC_CHECK(cmd, data);
  frame[4] = FRAME_TAIL;

  for (uint8_t i = 0; i < 5U; i++)
  {
    timeout = 100000U;
    while ((USART1->SR & USART_SR_TXE) == 0U)
    {
      if (--timeout == 0U) return;
    }
    USART1->DR = frame[i];
  }

  timeout = 100000U;
  while ((USART1->SR & USART_SR_TC) == 0U)
  {
    if (--timeout == 0U) return;
  }
}

static void UartComm_SendStatus(void)
{
  uint8_t st = (uint8_t)Curtain_GetState();
  UartComm_SendFrame(CMD_STATUS, st);
  last_report_tick = HAL_GetTick();
}

void UartComm_ReportStatus(void)
{
  UartComm_SendStatus();
}

static void UartComm_RestartRx(void)
{
  __HAL_UART_CLEAR_OREFLAG(&huart1);
  __HAL_UNLOCK(&huart1);
  huart1.RxState = HAL_UART_STATE_READY;
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

void UartComm_Init(void)
{
  parse_state = WAIT_HEAD;
  query_flag = 0;
  UartComm_RestartRx();
}

void UartComm_Process(void)
{
  /* 仅当接收状态机处于 READY 时兜底重挂，不打断 BUSY_RX */
  if (huart1.RxState == HAL_UART_STATE_READY)
  {
    UartComm_RestartRx();
  }

  if (query_flag != 0U)
  {
    query_flag = 0U;
    UartComm_SendStatus();
  }

  /* 状态变化主动上报 */
  static CurtainState last_state = CURTAIN_STOPPED;
  CurtainState cur = Curtain_GetState();
  if (cur != last_state)
  {
    last_state = cur;
    UartComm_SendStatus();
  }

  /* 3000ms 周期上报 */
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - last_report_tick) >= 3000U)
  {
    UartComm_SendStatus();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint8_t b = rx_byte;

    switch (parse_state)
    {
    case WAIT_HEAD:
      if (b == FRAME_HEAD) parse_state = WAIT_CMD;
      break;

    case WAIT_CMD:
      rx_cmd = b;
      parse_state = WAIT_DATA;
      break;

    case WAIT_DATA:
      rx_data = b;
      parse_state = WAIT_CHECK;
      break;

    case WAIT_CHECK:
      if (b == CALC_CHECK(rx_cmd, rx_data))
        parse_state = WAIT_TAIL;
      else
        parse_state = (b == FRAME_HEAD) ? WAIT_CMD : WAIT_HEAD;
      break;

    case WAIT_TAIL:
      if (b == FRAME_TAIL)
      {
        if (rx_cmd == CMD_QUERY)
        {
          query_flag = 1U;
        }
        else if (rx_cmd == CMD_CURTAIN || rx_cmd == CMD_MOTOR)
        {
          if (curtainCmdQueue != NULL)
          {
            uint16_t packet = ((uint16_t)rx_cmd << 8) | rx_data;
            (void)osMessageQueuePut(curtainCmdQueue, &packet, 0U, 0U);
          }
        }
      }
      else
      {
        parse_state = (b == FRAME_HEAD) ? WAIT_CMD : WAIT_HEAD;
      }

      if (b == FRAME_TAIL)
      {
        parse_state = WAIT_HEAD;
      }
      break;

    default:
      parse_state = WAIT_HEAD;
      break;
    }

    __HAL_UNLOCK(huart);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    UartComm_RestartRx();
  }
}