#ifndef __LPF_H
#define __LPF_H

#include <stdint.h>

typedef struct
{
  int32_t y;       /* 滤波输出 */
  int32_t rem;     /* 余数累加，减小截断误差 */
} LpfInt_t;

void Lpf_Init(LpfInt_t *f, int32_t init_val);

/*
 * alpha_q8: 0~256，越大越跟随输入
 * 例：alpha_q8=32 约等于 alpha=0.125
 */
int32_t Lpf_Update(LpfInt_t *f, int32_t x, uint16_t alpha_q8);

#endif