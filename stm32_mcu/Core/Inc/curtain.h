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

/* 0~100 设置目标位置，配合协议 DATA=0x80|percent */
void Curtain_SetTargetPercent(uint8_t percent);

uint16_t Curtain_GetPositionPermille(void); /* 0~1000 */
uint8_t  Curtain_GetPositionPercent(void);  /* 0~100 */
int32_t  Curtain_GetVelocityQ(void);

#endif