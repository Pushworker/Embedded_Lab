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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "protocol.h"
#include "input.h"
#include "curtain.h"
#include "uart_comm.h"
#include "oled.h"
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
osThreadId_t displayTaskHandle;
const osThreadAttr_t displayTask_attributes = {
  .name = "displayTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
osThreadId_t controlTaskHandle;
const osThreadAttr_t controlTask_attributes = {
  .name = "controlTask",
  .stack_size = 256 * 4,                 /* 约 1KB 栈 */
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* 串口命令队列：8 个元素，每个 uint16_t */
osMessageQueueId_t curtainCmdQueue = NULL;

osThreadId_t commTaskHandle;
const osThreadAttr_t commTask_attributes = {
  .name = "commTask",
  .stack_size = 256 * 4,                    /* 约 1KB 栈 */
  .priority = (osPriority_t) osPriorityNormal,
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
void StartDisplayTask(void *argument);
void StartControlTask(void *argument);
void StartCommTask(void *argument);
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
  curtainCmdQueue = osMessageQueueNew(8U, sizeof(uint16_t), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of heartbeatTask */
  heartbeatTaskHandle = osThreadNew(StartHeartbeatTask, NULL, &heartbeatTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  displayTaskHandle = osThreadNew(StartDisplayTask, NULL, &displayTask_attributes);
  controlTaskHandle = osThreadNew(StartControlTask, NULL, &controlTask_attributes);
  commTaskHandle = osThreadNew(StartCommTask, NULL, &commTask_attributes);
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
void StartDisplayTask(void *argument)
{
  /* USER CODE BEGIN StartDisplayTask */
  uint32_t tick = osKernelGetTickCount();

  for (;;)
  {
    OLED_ShowCurtainStatus((uint8_t)Curtain_GetState());
    tick += 300U;
    osDelayUntil(tick);
  }
  /* USER CODE END StartDisplayTask */
}

void StartCommTask(void *argument)
{
  /* USER CODE BEGIN StartCommTask */
  uint32_t tick = osKernelGetTickCount();

  for (;;)
  {
    UartComm_Process();
    tick += 10U;
    osDelayUntil(tick);
  }
  /* USER CODE END StartCommTask */
}

void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  uint32_t last_blink_tick = 0;
  uint32_t tick = osKernelGetTickCount();

  for (;;)
  {
    uint32_t now = HAL_GetTick();
    uint16_t packet;

    while (osMessageQueueGet(curtainCmdQueue, &packet, NULL, 0U) == osOK)
    {
      uint8_t cmd  = (uint8_t)(packet >> 8);
      uint8_t data = (uint8_t)(packet & 0xFFU);

      if (cmd == CMD_CURTAIN)
      {
        if (data & 0x80U)
        {
          Curtain_SetTargetPercent((uint8_t)(data & 0x7FU));
        }
        else if (data == CURTAIN_OPEN)       Curtain_Open();
        else if (data == CURTAIN_CLOSE)      Curtain_Close();
        else                                 Curtain_Stop();
      }
      else if (cmd == CMD_MOTOR)
      {
        if (data == 0U)      Curtain_Stop();
        else if (data == 1U) Curtain_Open();
        else if (data == 2U) Curtain_Close();
      }
    }

    Input_Update();
    Curtain_Update();

    CurtainState cur = Curtain_GetState();
    if (cur == CURTAIN_FAULT)
    {
      if (now - last_blink_tick >= 200U)
      {
        last_blink_tick = now;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      }
    }
    else if (cur == CURTAIN_OPENING || cur == CURTAIN_CLOSING)
    {
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    }
    else
    {
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    }

    tick += 10U;
    osDelayUntil(tick);
  }
  /* USER CODE END StartControlTask */
}
/* USER CODE END Application */

