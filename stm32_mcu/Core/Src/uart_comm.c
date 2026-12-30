#include "uart_comm.h"
#include "protocol.h"
#include "curtain.h"
#include "motor.h"
#include "usart.h"

/* 接收状态机 */
typedef enum
{
  WAIT_HEAD = 0,
  WAIT_CMD,
  WAIT_DATA,
  WAIT_CHECK,
  WAIT_TAIL
} ParseState;

static ParseState parse_state = WAIT_HEAD;
static uint8_t rx_byte = 0;
static uint8_t rx_cmd = 0;
static uint8_t rx_data = 0;

/*
 * 待处理命令：
 * 高 8 位 = cmd，低 8 位 = data
 * 0 表示没有待处理命令
 */
static volatile uint16_t pending_packet = 0;

/* 发送一帧 5 字节数据 */
static void UartComm_SendFrame(uint8_t cmd, uint8_t data)
{
  uint8_t frame[5];

  frame[0] = FRAME_HEAD;
  frame[1] = cmd;
  frame[2] = data;
  frame[3] = CALC_CHECK(cmd, data);
  frame[4] = FRAME_TAIL;

  HAL_UART_Transmit(&huart1, frame, sizeof(frame), 100);
}

/* 上报当前窗帘状态：0 停止，1 打开中，2 关闭中，3 故障 */
static void UartComm_SendStatus(void)
{
  uint8_t st = (uint8_t)Curtain_GetState();
  UartComm_SendFrame(CMD_STATUS, st);
}

void UartComm_Init(void)
{
  parse_state = WAIT_HEAD;
  pending_packet = 0;

  /* 启动单字节中断接收 */
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

void UartComm_Process(void)
{
  uint16_t packet;

  /* 取出中断里收到的完整帧，短暂关中断避免被新帧覆盖 */
  __disable_irq();
  packet = pending_packet;
  pending_packet = 0;
  __enable_irq();

  if (packet != 0)
  {
    uint8_t cmd = (uint8_t)(packet >> 8);
    uint8_t data = (uint8_t)(packet & 0xFF);

    if (cmd == CMD_CURTAIN)
    {
      if (data == CURTAIN_OPEN)
      {
        Curtain_Open();
      }
      else if (data == CURTAIN_CLOSE)
      {
        Curtain_Close();
      }
      else
      {
        Curtain_Stop();
      }
    }
    else if (cmd == CMD_MOTOR)
    {
      /* 兼容旧测试：0 停止，1 开，2 关 */
      if (data == 0)      Curtain_Stop();
      else if (data == 1) Curtain_Open();
      else if (data == 2) Curtain_Close();
    }
    else if (cmd == CMD_QUERY)
    {
      UartComm_SendStatus();
    }
    else if (cmd == CMD_LED)
    {
      /* 预留测试命令，当前不覆盖 PC13 状态指示 */
    }
  }

  /* 每 500ms 主动上报一次状态 */
  static uint32_t last_report_tick = 0;
  uint32_t now = HAL_GetTick();

  if (now - last_report_tick >= 500U)
  {
    last_report_tick = now;
    UartComm_SendStatus();
  }
}

/* 串口接收完成回调：每收到 1 字节进一次 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint8_t b = rx_byte;

    switch (parse_state)
    {
    case WAIT_HEAD:
      if (b == FRAME_HEAD)
      {
        parse_state = WAIT_CMD;
      }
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
      {
        parse_state = WAIT_TAIL;
      }
      else
      {
        parse_state = WAIT_HEAD;
      }
      break;

    case WAIT_TAIL:
      if (b == FRAME_TAIL)
      {
        /* 完整有效帧，留给主循环处理 */
        pending_packet = ((uint16_t)rx_cmd << 8) | rx_data;
      }
      parse_state = WAIT_HEAD;
      break;

    default:
      parse_state = WAIT_HEAD;
      break;
    }

    /* 继续接收下一字节 */
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}