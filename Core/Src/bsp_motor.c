/**
 ******************************************************************************
 * @file    bsp_motor.c
 * @brief   四路电机 PWM（AT8236，符号-幅值方式）
 *
 *  每路电机有两个 PWM 输入（IN1/IN2），用"哪个通道给 PWM"来决定方向：
 *     duty > 0 : ch_a 输出 PWM，ch_b = 0  -> 正转
 *     duty < 0 : ch_b 输出 PWM，ch_a = 0  -> 反转
 *     duty = 0 : 两通道都 0             -> 滑行停止
 *
 *  注意 TIM1 的 CH2/CH3 用的是互补通道（PB0/PB1 = CH2N/CH3N），
 *  必须用 HAL_TIMEx_PWMN_Start 而不是 HAL_TIM_PWM_Start。
 ******************************************************************************
 */
#include "main.h"
#include "bsp_motor.h"

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim8;

typedef struct {
  TIM_HandleTypeDef *htim;
  uint32_t ch_a;      /* 正向 PWM 通道 */
  uint32_t ch_b;      /* 反向 PWM 通道 */
  uint8_t  a_is_n;    /* ch_a 是否为互补(N)通道 */
  uint8_t  b_is_n;    /* ch_b 是否为互补(N)通道 */
  int8_t   dir;       /* 方向校准 */
} motor_cfg_t;

/* 轮序：FL, FR, RL, RR */
static const motor_cfg_t motors[4] = {
  { &htim1, M_A_PWM_CH_A, M_A_PWM_CH_B, 0, 1, DIR_FL },  /* FL  CN8  */
  { &htim8, M_B_PWM_CH_A, M_B_PWM_CH_B, 0, 0, DIR_FR },  /* FR  CN9  */
  { &htim8, M_C_PWM_CH_A, M_C_PWM_CH_B, 0, 0, DIR_RL },  /* RL  CN10 */
  { &htim1, M_D_PWM_CH_A, M_D_PWM_CH_B, 0, 1, DIR_RR },  /* RR  CN11 */
};

static void pwm_channel_config(TIM_HandleTypeDef *htim, uint32_t ch)
{
  TIM_OC_InitTypeDef s = {0};
  s.OCMode        = TIM_OCMODE_PWM1;
  s.Pulse         = 0;
  s.OCPolarity    = TIM_OCPOLARITY_HIGH;
  s.OCNPolarity   = TIM_OCNPOLARITY_HIGH;
  s.OCFastMode    = TIM_OCFAST_DISABLE;
  s.OCIdleState   = TIM_OCIDLESTATE_RESET;
  s.OCNIdleState  = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(htim, &s, ch) != HAL_OK)
  {
    Error_Handler();
  }
}

static void pwm_channel_start(TIM_HandleTypeDef *htim, uint32_t ch, uint8_t is_n)
{
  if (is_n)
  {
    HAL_TIMEx_PWMN_Start(htim, ch);
  }
  else
  {
    HAL_TIM_PWM_Start(htim, ch);
  }
}

void motor_init(void)
{
  htim1.Instance               = TIM1;
  htim1.Init.Prescaler         = 0;
  htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim1.Init.Period            = PWM_PERIOD;
  htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }

  htim8.Instance               = TIM8;
  htim8.Init.Prescaler         = 0;
  htim8.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim8.Init.Period            = PWM_PERIOD;
  htim8.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }

  /* 配置全部 8 个通道（TIM1 四个 + TIM8 四个） */
  pwm_channel_config(&htim1, TIM_CHANNEL_1);
  pwm_channel_config(&htim1, TIM_CHANNEL_2);
  pwm_channel_config(&htim1, TIM_CHANNEL_3);
  pwm_channel_config(&htim1, TIM_CHANNEL_4);
  pwm_channel_config(&htim8, TIM_CHANNEL_1);
  pwm_channel_config(&htim8, TIM_CHANNEL_2);
  pwm_channel_config(&htim8, TIM_CHANNEL_3);
  pwm_channel_config(&htim8, TIM_CHANNEL_4);

  /* 启动通道：TIM1 的 CH1/CH4 是主输出，CH2/CH3 是互补输出 */
  pwm_channel_start(&htim1, TIM_CHANNEL_1, 0);   /* PA8  */
  pwm_channel_start(&htim1, TIM_CHANNEL_2, 1);   /* PB0 (CH2N) */
  pwm_channel_start(&htim1, TIM_CHANNEL_3, 1);   /* PB1 (CH3N) */
  pwm_channel_start(&htim1, TIM_CHANNEL_4, 0);   /* PA11 */
  pwm_channel_start(&htim8, TIM_CHANNEL_1, 0);   /* PC6  */
  pwm_channel_start(&htim8, TIM_CHANNEL_2, 0);   /* PC7  */
  pwm_channel_start(&htim8, TIM_CHANNEL_3, 0);   /* PC8  */
  pwm_channel_start(&htim8, TIM_CHANNEL_4, 0);   /* PC9  */

  motor_all_stop();
}

void motor_set_duty(uint8_t idx, int32_t duty)
{
  const motor_cfg_t *m = &motors[idx];
  int32_t  v   = (int32_t)duty * m->dir;
  uint32_t mag;

  if (v < 0) { mag = (uint32_t)(-v); }
  else       { mag = (uint32_t)(v); }

  if (mag > PWM_MAX) { mag = PWM_MAX; }
#if !SPEED_LOOP_ENABLE
  /* 死区只用于开环模式；PID 模式下小输出由积分自己补，强制死区反而会原地抖动 */
  if (mag != 0U && mag < MOTOR_DEADZONE) { mag = MOTOR_DEADZONE; }
#endif

  if (v >= 0)
  {
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_a, mag);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_b, 0);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_a, 0);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_b, mag);
  }
}

void motor_all_stop(void)
{
  for (uint8_t i = 0; i < 4; i++)
  {
    motor_set_duty(i, 0);
  }
}
