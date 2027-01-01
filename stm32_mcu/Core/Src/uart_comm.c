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

/* 中断里读写的接收变量加 volatile */
static volatile uint8_t rx_byte = 0;
static uint8_t rx_cmd = 0;
static uint8_t rx_data = 0;

/*
 * 待处理命令：
 * 高 8 位 = cmd，低 8 位 = data
 * 0 表示没有待处理命令
 */
static volatile uint16_t pending_packet = 0;

/*
 * 发送一帧 5 字节数据。
 * 注意：这里直接用寄存器发送，不用 HAL_UART_Transmit。
 * 原因：HAL_UART_Transmit 会占用 huart->Lock 约 0.43ms(115200 下发5字节)，
 * 如果此时串口接收中断到达，回调里的 HAL_UART_Receive_IT 抢锁失败，
 * 会导致接收中断链断掉、后续命令全部收不到。
 */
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
      if (--timeout == 0U)
      {
        return;
      }
    }
    USART1->DR = frame[i];
  }

  /* 等最后一个字节移位完成 */
  timeout = 100000U;
  while ((USART1->SR & USART_SR_TC) == 0U)
  {
    if (--timeout == 0U)
    {
      return;
    }
  }
}

/* 上报当前窗帘状态：0停止 1打开中 2关闭中 3故障 */
static void UartComm_SendStatus(void)
{
  uint8_t st = (uint8_t)Curtain_GetState();
  UartComm_SendFrame(CMD_STATUS, st);
  
}

void UartComm_ReportStatus(void)
{
  UartComm_SendStatus();
}

/* 重新挂接收的公共函数，防止 HAL 锁未释放导致挂载失败 */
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
  pending_packet = 0;

  /* 启动单字节中断接收 */
  UartComm_RestartRx();
}

void UartComm_Process(void)
{
  uint16_t packet;

  __disable_irq();
  packet = pending_packet;
  pending_packet = 0;
  __enable_irq();

  if (packet != 0U)
  {
    uint8_t cmd  = (uint8_t)(packet >> 8);
    uint8_t data = (uint8_t)(packet & 0xFFU);

    if (cmd == CMD_CURTAIN || cmd == CMD_MOTOR)
    {
      /* 不在这里动电机，发给 ControlTask 处理 */
      if (curtainCmdQueue != NULL)
      {
        osMessageQueuePut(curtainCmdQueue, &packet, 0U, 0U);
      }
    }
    else if (cmd == CMD_QUERY)
    {
      /* 查询直接回当前状态，串口只由 CommTask 发 */
      UartComm_SendStatus();
    }
    else if (cmd == CMD_LED)
    {
      /* 预留 */
    }
  }

  /* 状态变化由 CommTask 轮询上报，替代原来 ControlTask 里的 UartComm_ReportStatus */
  static CurtainState last_state = CURTAIN_STOPPED;
  CurtainState cur = Curtain_GetState();
  if (cur != last_state)
  {
    last_state = cur;
    UartComm_SendStatus();
  }

  /* 周期上报 3000ms，保持 ESP32 5s 链路检测不超时 */
  static uint32_t last_report_tick = 0;
  uint32_t now = HAL_GetTick();

  if (now - last_report_tick >= 3000U)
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

    /* 继续接收下一字节；先解锁防止极端情况下 HAL 锁残留 */
    __HAL_UNLOCK(huart);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

/* 串口错误回调：出现 ORE 溢出/噪声错误后自动恢复接收 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    UartComm_RestartRx();
  }
}