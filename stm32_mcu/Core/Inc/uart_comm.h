#ifndef __UART_COMM_H
#define __UART_COMM_H

#include "main.h"
#include "cmsis_os.h"

extern osMessageQueueId_t curtainCmdQueue;

void UartComm_Init(void);
void UartComm_Process(void);
void UartComm_ReportStatus(void);

#endif