/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2027 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "input.h"
#include "curtain.h"
#include "uart_comm.h"
#include "oled.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
  osThreadId_t controlTaskHandle;
const osThreadAttr_t controlTask_attributes = {
  .name = "controlTask",
  .stack_size = 256 * 4,                 /* 约 1KB 栈 */
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* USER CODE END Variables */
/* Definitions for heartbeatTask */
osThreadId_t heartbeatTaskHandle;
const osThreadAttr_t heartbeatTask_attributes = {
  .name = "heartbeatTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartControlTask(void *argument);
/* USER CODE END FunctionPrototypes */

void StartHeartbeatTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of heartbeatTask */
  heartbeatTaskHandle = osThreadNew(StartHeartbeatTask, NULL, &heartbeatTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  controlTaskHandle = osThreadNew(StartControlTask, NULL, &controlTask_attributes);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartHeartbeatTask */
/**
  * @brief  Function implementing the heartbeatTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartHeartbeatTask */
void StartHeartbeatTask(void *argument)
{
  /* USER CODE BEGIN StartHeartbeatTask */
  /* Infinite loop */
  for(;;)
  {
   osDelay(1000);   /* 暂时空转，避免和窗帘状态指示抢 PC13 */
  }
  /* USER CODE END StartHeartbeatTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  uint32_t last_oled_tick = 0;
  uint32_t last_blink_tick = 0;

    for (;;)
  {
    uint32_t now = HAL_GetTick();
    static uint32_t last_oled_tick = 0;
    static uint32_t last_blink_tick = 0;

    /* 记录更新前状态，用来检测超时、限位、按键引起的跳变 */
    CurtainState s_before = Curtain_GetState();

    Input_Update();
    Curtain_Update();

    CurtainState s_after = Curtain_GetState();
    if (s_after != s_before)
    {
      /* 超时进 FAULT、限位停止、按键变化，立刻主动上报 */
      UartComm_ReportStatus();
    }

    /* 串口命令处理：内部处理完命令本身已经回状态 */
    UartComm_Process();

    /* PC13 指示：停止灭，运行常亮，故障 200ms 慢闪 */
    if (Curtain_GetState() == CURTAIN_FAULT)
    {
      if (now - last_blink_tick >= 200U)
      {
        last_blink_tick = now;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      }
    }
    else if (Curtain_GetState() == CURTAIN_OPENING ||
             Curtain_GetState() == CURTAIN_CLOSING)
    {
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    }
    else
    {
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    }

    /* OLED 300ms 刷新 */
    if (now - last_oled_tick >= 3000U)
    {
      last_oled_tick = now;
      OLED_ShowCurtainStatus((uint8_t)Curtain_GetState());
    }

    osDelay(10);
  }
  /* USER CODE END StartControlTask */
}
/* USER CODE END Application */

