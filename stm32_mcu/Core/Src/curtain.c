#include "curtain.h"
#include "motor.h"
#include "input.h"

/* ================= 参数区 ================= */
#define CURTAIN_POS_MAX        1000U     /* 0~1000 对应 0.0%~100.0% */
#define CURTAIN_DT_MS          10U       /* ControlTask 周期 10ms */

#define CURTAIN_TRAVEL_MS      10000U    /* 全行程时间，按实际窗帘标定 */
#define CURTAIN_ACCEL_MS       1000U     /* 加速/减速时间 */
#define CURTAIN_TIMEOUT_MS     15000U    /* 超时保护，需大于全行程 */

#define CURTAIN_VEL_SCALE      1000      /* 速度定点缩放：1/1000 位置单位/拍 */
#define CURTAIN_PWM_MAX        75U       /* 最大 PWM 占空比 */
#define CURTAIN_PWM_MIN        20U       /* 克服静摩擦的最小 PWM */

/* 梯形速度参数计算：
 * T = 全行程/10ms 拍数
 * Ta = 加速时间/10ms 拍数
 * vmax = 2D / (T + Ta)
 */
#define CURTAIN_T_TICKS   (CURTAIN_TRAVEL_MS / CURTAIN_DT_MS)
#define CURTAIN_TA_TICKS  (CURTAIN_ACCEL_MS / CURTAIN_DT_MS)
#define CURTAIN_VMAX_Q    ((2 * (int32_t)CURTAIN_POS_MAX * CURTAIN_VEL_SCALE) / \
                           ((int32_t)CURTAIN_T_TICKS + (int32_t)CURTAIN_TA_TICKS))
#define CURTAIN_ACCEL_Q   (CURTAIN_VMAX_Q / (int32_t)CURTAIN_TA_TICKS)
/* ========================================== */

static CurtainState curtain_state = CURTAIN_STOPPED;

static int32_t position    = 0;   /* 当前估算位置 0~1000 */
static int32_t target_pos  = 0;   /* 目标位置 0~1000 */
static int32_t velocity_q  = 0;   /* 定点速度：正开、负关 */
static int32_t pos_acc     = 0;   /* 位置积分余数累加器 */

static uint32_t run_start_tick = 0;

/* 按键边沿检测 */
static uint8_t last_key_open  = 0;
static uint8_t last_key_close = 0;
static uint8_t last_key_stop  = 0;

/* 确保加速度不为 0 */
static int32_t get_accel_q(void)
{
  int32_t a = CURTAIN_ACCEL_Q;
  return (a < 1) ? 1 : a;
}

static int32_t get_vmax_q(void)
{
  int32_t v = CURTAIN_VMAX_Q;
  return (v < 1) ? 1 : v;
}

void Curtain_Init(void)
{
  curtain_state = CURTAIN_STOPPED;
  velocity_q = 0;
  pos_acc = 0;

  /* 上电根据限位粗校准 */
  if (Input_LimitOpen())
  {
    position = (int32_t)CURTAIN_POS_MAX;
  }
  else
  {
    position = 0;   /* 默认按全关处理，之后碰到限位会强制校准 */
  }
  target_pos = position;

  Motor_Stop();
}

void Curtain_Open(void)
{
  if (Input_LimitOpen())
  {
    position = (int32_t)CURTAIN_POS_MAX;
    target_pos = position;
    velocity_q = 0;
    pos_acc = 0;
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
    return;
  }

  if (curtain_state == CURTAIN_STOPPED || curtain_state == CURTAIN_FAULT)
  {
    velocity_q = 0;
    pos_acc = 0;
  }

  target_pos = (int32_t)CURTAIN_POS_MAX;
  curtain_state = CURTAIN_OPENING;
  run_start_tick = HAL_GetTick();
}

void Curtain_Close(void)
{
  if (Input_LimitClose())
  {
    position = 0;
    target_pos = 0;
    velocity_q = 0;
    pos_acc = 0;
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
    return;
  }

  if (curtain_state == CURTAIN_STOPPED || curtain_state == CURTAIN_FAULT)
  {
    velocity_q = 0;
    pos_acc = 0;
  }

  target_pos = 0;
  curtain_state = CURTAIN_CLOSING;
  run_start_tick = HAL_GetTick();
}

void Curtain_Stop(void)
{
  Motor_Stop();
  velocity_q = 0;
  pos_acc = 0;
  curtain_state = CURTAIN_STOPPED;
}

CurtainState Curtain_GetState(void)
{
  return curtain_state;
}

uint16_t Curtain_GetPositionPermille(void)
{
  return (uint16_t)position;
}

uint8_t Curtain_GetPositionPercent(void)
{
  /* 0~1000 → 0~100%，四舍五入 */
  int32_t pct = (position + 5) / 10;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return (uint8_t)pct;
}

int32_t Curtain_GetVelocityQ(void)
{
  return velocity_q;
}

/* 梯形速度更新 + 定点位置积分 */
static void curtain_motion_update(void)
{
  int32_t vmax_q  = get_vmax_q();
  int32_t accel_q = get_accel_q();

  int32_t rem = target_pos - position;

  if (rem == 0)
  {
    Motor_Stop();
    velocity_q = 0;
    pos_acc = 0;
    curtain_state = CURTAIN_STOPPED;
    return;
  }

  int32_t dir = (rem > 0) ? 1 : -1;   /* +1 开，-1 关 */

  int32_t abs_v = (velocity_q >= 0) ? velocity_q : -velocity_q;
  /* 减速距离估算：v^2 / (2*a*SCALE)，单位：位置单位 0~1000 */
  int32_t stop_dist = (abs_v * abs_v) / (2 * accel_q * CURTAIN_VEL_SCALE);

  int32_t accel_cmd = 0;

  if (dir > 0)
  {
    if (velocity_q < 0)
    {
      /* 当前在反转，先向 0 制动 */
      accel_cmd = accel_q;
    }
    else if (velocity_q > 0 && rem <= stop_dist)
    {
      /* 接近目标，减速 */
      accel_cmd = -accel_q;
    }
    else if (velocity_q < vmax_q)
    {
      accel_cmd = accel_q;
    }
  }
  else
  {
    if (velocity_q > 0)
    {
      accel_cmd = -accel_q;
    }
    else if (velocity_q < 0 && (-rem) <= stop_dist)
    {
      accel_cmd = accel_q;
    }
    else if (velocity_q > -vmax_q)
    {
      accel_cmd = -accel_q;
    }
  }

  velocity_q += accel_cmd;
  if (velocity_q >  vmax_q) velocity_q =  vmax_q;
  if (velocity_q < -vmax_q) velocity_q = -vmax_q;

  /* 定点位置积分：pos_acc += v_q，余数保留 */
  pos_acc += velocity_q;
  int32_t dp = pos_acc / CURTAIN_VEL_SCALE;
  pos_acc %= CURTAIN_VEL_SCALE;
  position += dp;

  /* 边界处理 */
  if (position <= 0)
  {
    position = 0;
  }
  if (position >= (int32_t)CURTAIN_POS_MAX)
  {
    position = (int32_t)CURTAIN_POS_MAX;
  }

  /* 到达目标或越过目标：停 */
  if ((dir > 0 && position >= target_pos) ||
      (dir < 0 && position <= target_pos))
  {
    position = target_pos;
    velocity_q = 0;
    pos_acc = 0;
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
    return;
  }

  /* 速度映射到 PWM：保留最小启动占空比 */
  int32_t abs_v_now = (velocity_q >= 0) ? velocity_q : -velocity_q;
  if (abs_v_now == 0)
  {
    Motor_Stop();
    return;
  }

  uint32_t pwm = (uint32_t)CURTAIN_PWM_MIN +
                 ((uint32_t)abs_v_now * (CURTAIN_PWM_MAX - CURTAIN_PWM_MIN)) / (uint32_t)vmax_q;
  if (pwm > 100U) pwm = 100U;

  if (velocity_q > 0)
  {
    Motor_Drive(1U, (uint8_t)pwm);
  }
  else
  {
    Motor_Drive(2U, (uint8_t)pwm);
  }
}

void Curtain_Update(void)
{
  uint32_t now = HAL_GetTick();

  /* 1. 本地按键边沿检测 */
  uint8_t k_open  = Input_KeyOpen();
  uint8_t k_close = Input_KeyClose();
  uint8_t k_stop  = Input_KeyStop();

  if (k_open  && !last_key_open)  Curtain_Open();
  if (k_close && !last_key_close) Curtain_Close();
  if (k_stop  && !last_key_stop)  Curtain_Stop();

  last_key_open  = k_open;
  last_key_close = k_close;
  last_key_stop  = k_stop;

  /* 2. 限位硬保护 + 位置校准 */
  if (curtain_state == CURTAIN_OPENING && Input_LimitOpen())
  {
    position = (int32_t)CURTAIN_POS_MAX;
    target_pos = position;
    velocity_q = 0;
    pos_acc = 0;
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
    return;
  }

  if (curtain_state == CURTAIN_CLOSING && Input_LimitClose())
  {
    position = 0;
    target_pos = 0;
    velocity_q = 0;
    pos_acc = 0;
    Motor_Stop();
    curtain_state = CURTAIN_STOPPED;
    return;
  }

  /* 3. 超时保护 */
  if ((curtain_state == CURTAIN_OPENING || curtain_state == CURTAIN_CLOSING) &&
      (now - run_start_tick >= CURTAIN_TIMEOUT_MS))
  {
    Motor_Stop();
    velocity_q = 0;
    pos_acc = 0;
    curtain_state = CURTAIN_FAULT;
    return;
  }

  /* 4. 运行中更新梯形速度与位置积分 */
  if (curtain_state == CURTAIN_OPENING || curtain_state == CURTAIN_CLOSING)
  {
    curtain_motion_update();
  }
}