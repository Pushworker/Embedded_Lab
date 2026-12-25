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

#endif