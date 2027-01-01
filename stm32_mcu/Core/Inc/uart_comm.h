#ifndef __UART_COMM_H
#define __UART_COMM_H

#include "main.h"
#include "cmsis_os2.h"

/* 串口命令队列：元素为 uint16_t，高8位 CMD，低8位 DATA */
extern osMessageQueueId_t curtainCmdQueue;

void UartComm_Init(void);
void UartComm_Process(void);
void UartComm_ReportStatus(void);

#endif