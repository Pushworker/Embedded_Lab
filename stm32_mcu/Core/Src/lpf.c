#include "lpf.h"

void Lpf_Init(LpfInt_t *f, int32_t init_val)
{
  f->y = init_val;
  f->rem = 0;
}

int32_t Lpf_Update(LpfInt_t *f, int32_t x, uint16_t alpha_q8)
{
  if (alpha_q8 > 256U) alpha_q8 = 256U;

  /* y += (x - y) * alpha_q8 / 256，余数保留 */
  int32_t delta = (x - f->y) * (int32_t)alpha_q8 + f->rem;
  int32_t step  = delta / 256;
  f->rem = delta % 256;
  f->y += step;

  return f->y;
}