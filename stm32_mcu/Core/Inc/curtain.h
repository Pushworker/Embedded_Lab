#ifndef __CURTAIN_H
#define __CURTAIN_H

#include "main.h"

typedef enum
{
  CURTAIN_STOPPED = 0,
  CURTAIN_OPENING,
  CURTAIN_CLOSING,
  CURTAIN_FAULT
} CurtainState;

void Curtain_Init(void);
void Curtain_Open(void);
void Curtain_Close(void);
void Curtain_Stop(void);
void Curtain_Update(void);
CurtainState Curtain_GetState(void);

/* 位置：0~1000 表示 0.0%~100.0% */
uint16_t Curtain_GetPositionPermille(void);
/* 位置：0~100% */
uint8_t Curtain_GetPositionPercent(void);
/* 调试用：当前定点速度，单位 1/1000 位置单位/10ms */
int32_t Curtain_GetVelocityQ(void);

#endif