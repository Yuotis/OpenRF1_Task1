/**
 ******************************************************************************
 * @file    chassis.c
 * @brief   麦克纳姆轮底盘：逆运动学 + 斜坡 + 归一化 + 死区/补偿
 *
 *  逆运动学（X 形安装，vx 前 / vy 左 / w 左转为正）：
 *    fl = vx - vy - w
 *    fr = vx + vy + w
 *    rl = vx + vy - w
 *    rr = vx - vy + w
 *  若某方向反了，优先改 board_config.h 里的 INVERT_VY / INVERT_W / DIR_xx。
 ******************************************************************************
 */
#include "main.h"
#include "chassis.h"
#include "bsp_motor.h"

#define ABSF(x) ((x) < 0.0f ? -(x) : (x))

static float cmd_vx;    /* 前进速度 mm/s */
static float cmd_vy;    /* 左移速度 mm/s */
static float cmd_w;     /* 旋转项 */

static float cur[4];    /* 各轮当前速度 mm/s */
static float tgt[4];    /* 各轮目标速度 mm/s */

static const float trim[4] = { TRIM_FL, TRIM_FR, TRIM_RL, TRIM_RR };

void chassis_init(void)
{
  cmd_vx = 0.0f;
  cmd_vy = 0.0f;
  cmd_w  = 0.0f;

  for (int i = 0; i < 4; i++)
  {
    cur[i] = 0.0f;
    tgt[i] = 0.0f;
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
}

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

  /* 斜坡（限加速度）+ 输出 PWM */
  for (int i = 0; i < 4; i++)
  {
    float d = tgt[i] - cur[i];
    if (d > step)       { cur[i] += step; }
    else if (d < -step) { cur[i] -= step; }
    else                { cur[i] = tgt[i]; }

    float duty = cur[i] / MAX_SPEED_MM_S * (float)PWM_MAX * trim[i];
    motor_set_duty(i, (int32_t)duty);
  }
}
