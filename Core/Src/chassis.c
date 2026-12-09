/**
 ******************************************************************************
 * @file    chassis.c
 * @brief   麦克纳姆轮底盘：逆运动学 + 目标斜坡 + 归一化 + 速度环 PID
 *
 *  逆运动学（X 形安装，vx 前 / vy 左 / w 左转为正）：
 *    fl = vx - vy - w
 *    fr = vx + vy + w
 *    rl = vx + vy - w
 *    rr = vx - vy + w
 *  若某方向反了，优先改 board_config.h 里的 INVERT_VY / INVERT_W / DIR_xx。
 *
 *  两种模式（board_config.h 的 SPEED_LOOP_ENABLE 切换）：
 *    开环：目标斜坡 -> 速度×比例×trim -> PWM（v1.0 行为）
 *    闭环：目标斜坡作为参考，100Hz 每轮 PID 用编码器反馈算 PWM，
 *          四轮实际速度真正相等，直线/横移更直，且不依赖电池电压。
 *
 *  PID 调参顺序：先只调 KP，能跟上后加 KI 消稳态误差，KD 一般保持 0。
 ******************************************************************************
 */
#include "main.h"
#include "chassis.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"

#define ABSF(x) ((x) < 0.0f ? -(x) : (x))

static float cmd_vx;    /* 前进速度 mm/s */
static float cmd_vy;    /* 左移速度 mm/s */
static float cmd_w;     /* 旋转项 */

static float ref[4];    /* 斜坡后的各轮目标速度 mm/s（PID 的参考输入） */
static float tgt[4];    /* 混控+归一化后的即时目标 */

static float trim[4] = { TRIM_FL, TRIM_FR, TRIM_RL, TRIM_RR };

/* PID 状态（每轮一组） */
static float pid_integral[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
static float pid_prev_err[4] = { 0.0f, 0.0f, 0.0f, 0.0f };

void chassis_init(void)
{
  cmd_vx = 0.0f;
  cmd_vy = 0.0f;
  cmd_w  = 0.0f;

  for (int i = 0; i < 4; i++)
  {
    ref[i] = 0.0f;
    tgt[i] = 0.0f;
    pid_integral[i] = 0.0f;
    pid_prev_err[i] = 0.0f;
  }
}

void chassis_set_command(float vx_mms, float vy_mms, float w_mms)
{
#if INVERT_VY
  vy_mms = -vy_mms;
#endif
#if INVERT_W
  w_mms = -w_mms;
#endif

  cmd_vx = vx_mms;
  cmd_vy = vy_mms;
  cmd_w  = w_mms * ROT_TERM_SCALE;
}

void chassis_stop(void)
{
  chassis_set_command(0.0f, 0.0f, 0.0f);

  /* 停车时清 PID 状态，否则积分残留会让轮子停不下来 */
  for (int i = 0; i < 4; i++)
  {
    pid_integral[i] = 0.0f;
    pid_prev_err[i] = 0.0f;
  }
}

/**
 * @brief 1kHz：逆运动学 + 归一化 + 目标斜坡
 *        开环模式下顺带把 PWM 输出了；闭环模式下 PWM 由 speed_loop 输出
 */
void chassis_tick(void)
{
  float step = MAX_ACCEL_MM_S2 / 1000.0f;   /* 每个 1ms 周期的速度增量 */

  /* 逆运动学 -> 各轮目标速度 */
  tgt[IDX_FL] = cmd_vx - cmd_vy - cmd_w;
  tgt[IDX_FR] = cmd_vx + cmd_vy + cmd_w;
  tgt[IDX_RL] = cmd_vx + cmd_vy - cmd_w;
  tgt[IDX_RR] = cmd_vx - cmd_vy + cmd_w;

  /* 归一化：任一目标超上限，整体等比缩放，避免某轮饱和跑偏 */
  float m = 0.0f;
  for (int i = 0; i < 4; i++)
  {
    float a = ABSF(tgt[i]);
    if (a > m) { m = a; }
  }
  if (m > MAX_SPEED_MM_S)
  {
    float k = MAX_SPEED_MM_S / m;
    for (int i = 0; i < 4; i++)
    {
      tgt[i] *= k;
    }
  }

#if SPEED_LOOP_ENABLE
  /* 闭环：斜坡只作用于目标参考，实际速度由 PID 追 */
  for (int i = 0; i < 4; i++)
  {
    float d = tgt[i] - ref[i];
    if (d > step)       { ref[i] += step; }
    else if (d < -step) { ref[i] -= step; }
    else                { ref[i] = tgt[i]; }
  }
#else
  /* 开环：斜坡 + 速度比例 + trim，直接输出（v1.0 行为） */
  for (int i = 0; i < 4; i++)
  {
    float d = tgt[i] - ref[i];
    if (d > step)       { ref[i] += step; }
    else if (d < -step) { ref[i] -= step; }
    else                { ref[i] = tgt[i]; }

    float duty = ref[i] / MAX_SPEED_MM_S * (float)PWM_MAX * trim[i];
    motor_set_duty(i, (int32_t)duty);
  }
#endif
}

/**
 * @brief 100Hz：每轮速度环 PID（仅闭环模式）
 *        err = ref - 实测速度；输出限幅 + 积分限幅（防饱和）
 */
/* 每轮是否使用速度环：C 口编码器只有一相有效，方向无法解出，改用开环 */
static const uint8_t use_pid[4] = { USE_PID_FL, USE_PID_FR, USE_PID_RL, USE_PID_RR };

/* 编码器读数方向补偿（正/反向分别放大） */
static const float meas_pos[4] = { MEAS_SCALE_POS_FL, MEAS_SCALE_POS_FR, MEAS_SCALE_POS_RL, MEAS_SCALE_POS_RR };
static const float meas_neg[4] = { MEAS_SCALE_NEG_FL, MEAS_SCALE_NEG_FR, MEAS_SCALE_NEG_RL, MEAS_SCALE_NEG_RR };

void chassis_speed_loop(void)
{
#if SPEED_LOOP_ENABLE
  const float dt = 0.01f;   /* 10ms */

  for (int i = 0; i < 4; i++)
  {
    /* 开环轮：直接按目标速度给前馈占空比，不用编码器反馈 */
    if (!use_pid[i])
    {
      float duty = ref[i] / MAX_SPEED_MM_S * (float)PWM_MAX * FF_SPEED * trim[i];
      if (duty >  (float)PWM_MAX) { duty =  (float)PWM_MAX; }
      if (duty < -(float)PWM_MAX) { duty = -(float)PWM_MAX; }
      motor_set_duty(i, (int32_t)duty);
      continue;
    }

    /* A 口（FL）正向编码器不可靠：正向按前馈开环驱动，反向仍闭环 */
    if (i == IDX_FL && ref[i] > 0.0f)
    {
      float duty = ref[i] / MAX_SPEED_MM_S * (float)PWM_MAX * FF_SPEED * trim[i];
      if (duty > (float)PWM_MAX) { duty = (float)PWM_MAX; }
      motor_set_duty(i, (int32_t)duty);
      pid_integral[i] = 0.0f;
      continue;
    }

    /* 单相编码器轮（C 口）：闭环在转速绝对值上，方向由指令符号决定 */
    if (i == IDX_RL)
    {
      float target = (ref[i] < 0.0f) ? -ref[i] : ref[i];
      float meas   = encoder_get_speed_mms(i);
      if (meas < 0.0f) { meas = -meas; }
      meas *= (ref[i] >= 0.0f) ? meas_pos[i] : meas_neg[i];

      float err = target - meas;
      pid_integral[i] += err * dt;
      if (pid_integral[i] >  PID_INT_LIMIT) { pid_integral[i] =  PID_INT_LIMIT; }
      if (pid_integral[i] < 0.0f)           { pid_integral[i] = 0.0f; }

      float out = KP_SPEED * err + KI_SPEED * pid_integral[i];
      out += target / MAX_SPEED_MM_S * (float)PWM_MAX * FF_SPEED * trim[i];
      if (out < 0.0f) { out = 0.0f; }
      if (ref[i] < 0.0f) { out = -out; }

      if (out >  (float)PWM_MAX) { out =  (float)PWM_MAX; }
      if (out < -(float)PWM_MAX) { out = -(float)PWM_MAX; }
      motor_set_duty(i, (int32_t)out);
      continue;
    }
    float now = encoder_get_speed_mms(i);
    /* 按运动方向补偿实测值（部分编码器正反向计数比例不同） */
    now *= (ref[i] >= 0.0f) ? meas_pos[i] : meas_neg[i];
    float err = ref[i] - now;

    /* 积分 + 限幅（轮子被卡住时防止积分爆炸） */
    pid_integral[i] += err * dt;
    if (pid_integral[i] >  PID_INT_LIMIT) { pid_integral[i] =  PID_INT_LIMIT; }
    if (pid_integral[i] < -PID_INT_LIMIT) { pid_integral[i] = -PID_INT_LIMIT; }

    /* 微分 */
    float deriv = (err - pid_prev_err[i]) / dt;
    pid_prev_err[i] = err;

    float out = KP_SPEED * err + KI_SPEED * pid_integral[i] + KD_SPEED * deriv;

    /* 前馈：按目标速度先给基础占空比，克服静摩擦、加快响应；trim 做每轮标定 */
    out += ref[i] / MAX_SPEED_MM_S * (float)PWM_MAX * FF_SPEED * trim[i];

    if (out >  PID_OUT_LIMIT) { out =  PID_OUT_LIMIT; }
    if (out < -PID_OUT_LIMIT) { out = -PID_OUT_LIMIT; }

    motor_set_duty(i, (int32_t)out);
  }
#endif
}

float chassis_get_ref(uint8_t idx)
{
  if (idx >= 4) { return 0.0f; }
  return ref[idx];
}

/* 运行时设置某轮前馈补偿（0.5~3.0），便于在线标定 */
void chassis_set_trim(uint8_t idx, float v)
{
  if (idx >= 4) { return; }
  if (v < 0.2f) { v = 0.2f; }
  if (v > 3.0f) { v = 3.0f; }
  trim[idx] = v;
}
