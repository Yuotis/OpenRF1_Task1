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
TIM_HandleTypeDef htim6;   /* C 口软件 PWM 时基 */

/* ---- C 口（PB0/PB1）软件 PWM -------------------------------------------------
 * TIM1 的互补通道 CH2N/CH3N 在本板子上不出波形（寄存器使能了也没输出），
 * 实测 PB0/PB1 当普通 GPIO 拉电平能正常驱动 C 口电机。
 * 这里用 TIM6 产生 2kHz 中断，做 100 级软件 PWM。 */
#define SOFT_STEPS   20U     /* 相位级数：TIM6 100kHz / 20 = 5kHz PWM，5% 分辨率 */
static volatile uint8_t soft_phase  = 0;
static volatile uint8_t soft_cmp_a  = 0;   /* PB0 高电平步数 */
static volatile uint8_t soft_cmp_b  = 0;   /* PB1 高电平步数 */

void TIM6_IRQHandler(void)
{
  if (TIM6->SR & TIM_SR_UIF)
  {
    TIM6->SR = (uint16_t)~TIM_SR_UIF;
    soft_phase++;
    if (soft_phase >= SOFT_STEPS) { soft_phase = 0U; }

    /* PB0 */
    if (soft_phase < soft_cmp_a) { GPIOB->BSRR = GPIO_PIN_0; }
    else                         { GPIOB->BSRR = (uint32_t)GPIO_PIN_0 << 16; }
    /* PB1 */
    if (soft_phase < soft_cmp_b) { GPIOB->BSRR = GPIO_PIN_1; }
    else                         { GPIOB->BSRR = (uint32_t)GPIO_PIN_1 << 16; }
  }
}

typedef struct {
  TIM_HandleTypeDef *htim;
  uint32_t ch_a;      /* 正向 PWM 通道 */
  uint32_t ch_b;      /* 反向 PWM 通道 */
  uint8_t  a_is_n;    /* ch_a 是否为互补(N)通道 */
  uint8_t  b_is_n;    /* ch_b 是否为互补(N)通道 */
  uint8_t  is_soft;   /* 1 = 用 PB0/PB1 软件 PWM（TIM1 互补通道不出波形） */
  int8_t   dir;       /* 方向校准 */
} motor_cfg_t;

/* 轮序：FL, FR, RL, RR（通道按原理图 + 实测修正） */
static const motor_cfg_t motors[4] = {
  { &htim8, M_A_PWM_CH_A, M_A_PWM_CH_B, 0, 0, 0, DIR_FL },  /* FL  CN8   PC6/PC7 */
  { &htim8, M_B_PWM_CH_A, M_B_PWM_CH_B, 0, 0, 0, DIR_FR },  /* FR  CN9   PC8/PC9 */
  { &htim1, M_C_PWM_CH_A, M_C_PWM_CH_B, 1, 1, 1, DIR_RL },  /* RL  CN10  PB0/PB1 软件 PWM */
  { &htim1, M_D_PWM_CH_A, M_D_PWM_CH_B, 0, 0, 0, DIR_RR },  /* RR  CN11  PA8/PA11 */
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

  /* 关键：只使用互补通道（CCxE=0）时，必须置 OSSR，否则 N 输出被强制关闭 */
  htim1.Instance->BDTR |= TIM_BDTR_OSSR;

  /* 启动通道：TIM1 CH1/CH4 主输出；CH2/CH3 不用（C 口走软件 PWM，PB0/PB1 已配成 GPIO） */
  pwm_channel_start(&htim1, TIM_CHANNEL_1, 0);   /* PA8  */
  pwm_channel_start(&htim1, TIM_CHANNEL_4, 0);   /* PA11 */
  pwm_channel_start(&htim8, TIM_CHANNEL_1, 0);   /* PC6  */
  pwm_channel_start(&htim8, TIM_CHANNEL_2, 0);   /* PC7  */
  pwm_channel_start(&htim8, TIM_CHANNEL_3, 0);   /* PC8  */
  pwm_channel_start(&htim8, TIM_CHANNEL_4, 0);   /* PC9  */

  /* ---- C 口软件 PWM：PB0/PB1 配成普通推挽输出 + TIM6 100kHz 中断（5kHz PWM）---- */
  {
    GPIO_InitTypeDef g = {0};
    g.Pin   = GPIO_PIN_0 | GPIO_PIN_1;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    GPIOB->BSRR = ((uint32_t)GPIO_PIN_0 << 16) | ((uint32_t)GPIO_PIN_1 << 16);

    htim6.Instance               = TIM6;
    __HAL_RCC_TIM6_CLK_ENABLE();
    htim6.Init.Prescaler         = 17;          /* 36MHz/18 = 2MHz */
    htim6.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim6.Init.Period            = 19;          /* 2MHz/20 = 100kHz 中断 */
    htim6.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK) { Error_Handler(); }
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_NVIC_SetPriority(TIM6_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM6_IRQn);
  }

  motor_all_stop();
}

void motor_set_duty(uint8_t idx, int32_t duty)
{
  const motor_cfg_t *m = &motors[idx];
  int32_t v = (int32_t)duty * m->dir;

  if (v >  (int32_t)PWM_MAX) { v =  (int32_t)PWM_MAX; }
  if (v < -(int32_t)PWM_MAX) { v = -(int32_t)PWM_MAX; }

  /* C 口：软件 PWM（PB0/PB1），20 级 */
  if (m->is_soft)
  {
    if (v == 0)
    {
      soft_cmp_a = 0U;
      soft_cmp_b = 0U;
    }
    else
    {
      /* 软 PWM 分辨率粗（20 级），小占空比带不动电机，给最小启动补偿 */
      if (v > 0 && v < 1800) { v = 1800; }
      if (v < 0 && v > -1800) { v = -1800; }
      int32_t a = ((int32_t)PWM_MAX + v) / 2;
      int32_t b = ((int32_t)PWM_MAX - v) / 2;
#if SOFT_PIN_SWAP
      { int32_t t = a; a = b; b = t; }
#endif
      soft_cmp_a = (uint8_t)((a * (int32_t)SOFT_STEPS) / (int32_t)PWM_MAX);
      soft_cmp_b = (uint8_t)((b * (int32_t)SOFT_STEPS) / (int32_t)PWM_MAX);
    }
    return;
  }

  /* 停止：两路都拉低（滑行） */
  if (v == 0)
  {
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_a, 0);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_b, 0);
    return;
  }

  /* AT8236 需要两个输入同时有效：锁相（互补）驱动
     v>0 -> ch_a 占空比 >50%，ch_b <50% ；v<0 反过来 */
  {
    uint32_t a = (uint32_t)(((int32_t)PWM_MAX + v) / 2);
    uint32_t b = (uint32_t)(((int32_t)PWM_MAX - v) / 2);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_a, a);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_b, b);
  }
}

void motor_all_stop(void)
{
  for (uint8_t i = 0; i < 4; i++)
  {
    motor_set_duty(i, 0);
  }
}

/* 互换通道驱动：用于验证 IN1/IN2 与 OUT1/OUT2 的对应关系（诊断用） */
void motor_set_duty_swap(uint8_t idx, int32_t duty)
{
  const motor_cfg_t *m = &motors[idx];
  int32_t v = (int32_t)duty * m->dir;
  uint32_t mag;
  if (v < 0) { mag = (uint32_t)(-v); } else { mag = (uint32_t)v; }
  if (mag > PWM_MAX) { mag = PWM_MAX; }
  if (v >= 0)
  {
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_a, 0);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_b, mag);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_a, mag);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_b, 0);
  }
}
void motor_set_comp(uint8_t idx, int32_t duty)
{
  const motor_cfg_t *m = &motors[idx];
  int32_t d = duty * m->dir;
  if (d >  (int32_t)PWM_MAX) { d =  (int32_t)PWM_MAX; }
  if (d < 0)                 { d = 0; }
  __HAL_TIM_SET_COMPARE(m->htim, m->ch_a, (uint32_t)d);
  __HAL_TIM_SET_COMPARE(m->htim, m->ch_b, (uint32_t)((int32_t)PWM_MAX - d));
}
