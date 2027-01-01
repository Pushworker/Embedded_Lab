#include "curtain.h"
#include "motor.h"
#include "input.h"

/* ================= 参数区 ================= */
#define CURTAIN_POS_MAX        1000U
#define CURTAIN_DT_MS          10U

#define CURTAIN_TRAVEL_MS      10000U   /* 全行程时间，按实际窗帘标定 */
#define CURTAIN_ACCEL_MS       1000U    /* 单侧加速时间 */
#define CURTAIN_TIMEOUT_MS     15000U   /* 必须大于全行程时间 */

#define CURTAIN_VEL_SCALE      1000
#define CURTAIN_PWM_MAX        75U
#define CURTAIN_PWM_MIN        20U

/* T = 全行程拍数，Ta = 单侧加速拍数
 * 梯形面积 D = vmax * (T - Ta)
 * 所以 vmax = D / (T - Ta)
 */
#define CURTAIN_T_TICKS   (CURTAIN_TRAVEL_MS / CURTAIN_DT_MS)
#define CURTAIN_TA_TICKS  (CURTAIN_ACCEL_MS / CURTAIN_DT_MS)
#define CURTAIN_VMAX_Q    (((int32_t)CURTAIN_POS_MAX * CURTAIN_VEL_SCALE) / \
                           ((int32_t)CURTAIN_T_TICKS - (int32_t)CURTAIN_TA_TICKS))
#define CURTAIN_ACCEL_Q   (CURTAIN_VMAX_Q / (int32_t)CURTAIN_TA_TICKS)
/* ========================================== */

static CurtainState curtain_state = CURTAIN_STOPPED;

static int32_t position    = 0;
static int32_t target_pos  = 0;
static int32_t velocity_q  = 0;
static int32_t pos_acc     = 0;

static uint32_t run_start_tick = 0;
static uint32_t last_update_tick = 0;

static uint8_t last_key_open  = 0;
static uint8_t last_key_close = 0;
static uint8_t last_key_stop  = 0;

static int32_t get_vmax_q(void)
{
  int32_t v = CURTAIN_VMAX_Q;
  return (v < 1) ? 1 : v;
}

static int32_t get_accel_q(void)
{
  int32_t a = CURTAIN_ACCEL_Q;
  return (a < 1) ? 1 : a;
}

void Curtain_Init(void)
{
  curtain_state = CURTAIN_STOPPED;
  velocity_q = 0;
  pos_acc = 0;
  last_update_tick = HAL_GetTick();

  if (Input_LimitOpen())
  {
    position = (int32_t)CURTAIN_POS_MAX;
  }
  else
  {
    position = 0;
  }
  target_pos = position;

  Motor_Stop();
}

void Curtain_Stop(void)
{
  Motor_Stop();
  velocity_q = 0;
  pos_acc = 0;
  curtain_state = CURTAIN_STOPPED;
}

void Curtain_SetTargetPercent(uint8_t percent)
{
  if (percent > 100U) percent = 100U;

  int32_t new_target = (int32_t)percent * 10;

  if (new_target == position)
  {
    Curtain_Stop();
    target_pos = position;
    return;
  }

  /* 运行中朝同一目标继续时，不重置超时保护 */
  if (target_pos == new_target &&
      ((new_target > position && curtain_state == CURTAIN_OPENING) ||
       (new_target < position && curtain_state == CURTAIN_CLOSING)))
  {
    return;
  }

  target_pos = new_target;
  curtain_state = (new_target > position) ? CURTAIN_OPENING : CURTAIN_CLOSING;
  run_start_tick = HAL_GetTick();
}

void Curtain_Open(void)
{
  if (Input_LimitOpen())
  {
    position = (int32_t)CURTAIN_POS_MAX;
    target_pos = position;
    Curtain_Stop();
    return;
  }

  /* 已经在打开且目标是全开：不重置超时 */
  if (curtain_state == CURTAIN_OPENING && target_pos == (int32_t)CURTAIN_POS_MAX)
  {
    return;
  }

  target_pos = (int32_t)CURTAIN_POS_MAX;

  if (curtain_state != CURTAIN_OPENING)
  {
    if (curtain_state == CURTAIN_STOPPED || curtain_state == CURTAIN_FAULT)
    {
      velocity_q = 0;
      pos_acc = 0;
    }
    curtain_state = CURTAIN_OPENING;
    run_start_tick = HAL_GetTick();
  }
}

void Curtain_Close(void)
{
  if (Input_LimitClose())
  {
    position = 0;
    target_pos = 0;
    Curtain_Stop();
    return;
  }

  if (curtain_state == CURTAIN_CLOSING && target_pos == 0)
  {
    return;
  }

  target_pos = 0;

  if (curtain_state != CURTAIN_CLOSING)
  {
    if (curtain_state == CURTAIN_STOPPED || curtain_state == CURTAIN_FAULT)
    {
      velocity_q = 0;
      pos_acc = 0;
    }
    curtain_state = CURTAIN_CLOSING;
    run_start_tick = HAL_GetTick();
  }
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
  int32_t pct = (position + 5) / 10;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return (uint8_t)pct;
}

int32_t Curtain_GetVelocityQ(void)
{
  return velocity_q;
}

/* dt_ms 是按实际调用间隔积分的毫秒数 */
static void curtain_motion_update(int32_t dt_ms)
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

  int32_t dir = (rem > 0) ? 1 : -1;

  int32_t abs_v = (velocity_q >= 0) ? velocity_q : -velocity_q;
  int32_t stop_dist = (abs_v * abs_v) / (2 * accel_q * CURTAIN_VEL_SCALE);

  int32_t accel_cmd = 0;

  if (dir > 0)
  {
    if (velocity_q < 0)
    {
      accel_cmd = accel_q;
    }
    else if (velocity_q > 0 && rem <= stop_dist)
    {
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

  int32_t old_v = velocity_q;
  velocity_q += accel_cmd;
  if (velocity_q >  vmax_q) velocity_q =  vmax_q;
  if (velocity_q < -vmax_q) velocity_q = -vmax_q;

  /* 方向过零反转：本拍先停一下，作为 10ms 死区 */
  if ((old_v > 0 && velocity_q < 0) || (old_v < 0 && velocity_q > 0))
  {
    Motor_Stop();
    return;
  }

  if (velocity_q == 0)
  {
    Motor_Stop();
    return;
  }

  /* 按实际 dt 积分：velocity_q 单位是“每 10ms 的位置千分单位” */
  pos_acc += velocity_q * dt_ms;

  int32_t divisor = CURTAIN_VEL_SCALE * (int32_t)CURTAIN_DT_MS;
  int32_t dp = pos_acc / divisor;
  pos_acc %= divisor;
  position += dp;

  if (position <= 0) position = 0;
  if (position >= (int32_t)CURTAIN_POS_MAX) position = (int32_t)CURTAIN_POS_MAX;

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

  int32_t abs_v_now = (velocity_q >= 0) ? velocity_q : -velocity_q;
  uint32_t pwm = (uint32_t)CURTAIN_PWM_MIN +
                 ((uint32_t)abs_v_now * (CURTAIN_PWM_MAX - CURTAIN_PWM_MIN)) /
                 (uint32_t)vmax_q;
  if (pwm > 100U) pwm = 100U;

  if (velocity_q > 0)
    Motor_Drive(1U, (uint8_t)pwm);
  else
    Motor_Drive(2U, (uint8_t)pwm);
}

void Curtain_Update(void)
{
  uint32_t now = HAL_GetTick();

  /* 实测 dt，限制在 5~50ms，防止异常 */
  int32_t dt_ms = (int32_t)(now - last_update_tick);
  if (dt_ms == 0 || dt_ms > 50)
  {
    dt_ms = (int32_t)CURTAIN_DT_MS;
  }
  else if (dt_ms < 5)
  {
    dt_ms = 5;
  }
  last_update_tick = now;

  /* 1. 按键边沿 */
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

  /* 4. 运行中更新运动 */
  if (curtain_state == CURTAIN_OPENING || curtain_state == CURTAIN_CLOSING)
  {
    curtain_motion_update(dt_ms);
  }
}