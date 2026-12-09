/**
 ******************************************************************************
 * @file    bsp_encoder.c
 * @brief   四路霍尔编码器（TIM2/3/4/5 编码器模式，四倍频）
 *
 *  轮序：FL=idx0(TIM5) FR=idx1(TIM4) RL=idx2(TIM3) RR=idx3(TIM2)
 ******************************************************************************
 */
#include "main.h"
#include "bsp_encoder.h"

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

static TIM_HandleTypeDef *enc_htim[4] = { &htim5, &htim4, &htim3, &htim2 };

static int32_t last_count[4] = { 0, 0, 0, 0 };
static float   speed_mms[4]  = { 0.0f, 0.0f, 0.0f, 0.0f };

static float counts_per_wheel_rev;   /* 输出轴每圈计数 */

void encoder_init(void)
{
  TIM_Encoder_InitTypeDef s = {0};

  counts_per_wheel_rev = (float)(ENCODER_LINES * 4 * GEAR_RATIO);

  htim2.Instance = TIM2;
  htim3.Instance = TIM3;
  htim4.Instance = TIM4;
  htim5.Instance = TIM5;

  /* 关键：HAL_TIM_Encoder_Init 内部会调用 TIM_Base_SetConfig(htim->Init)，
     必须先把时基字段填好，否则 ARR=0，计数器永远固定在 0 */
  for (int i = 0; i < 4; i++)
  {
    enc_htim[i]->Init.Prescaler         = 0;
    enc_htim[i]->Init.CounterMode       = TIM_COUNTERMODE_UP;
    enc_htim[i]->Init.Period            = 0xFFFF;
    enc_htim[i]->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    enc_htim[i]->Init.RepetitionCounter = 0;
    enc_htim[i]->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  }

  s.EncoderMode   = TIM_ENCODERMODE_TI12;       /* A/B 双相，四倍频 */
  s.IC1Polarity   = TIM_ICPOLARITY_RISING;
  s.IC1Selection  = TIM_ICSELECTION_DIRECTTI;
  s.IC1Prescaler  = TIM_ICPSC_DIV1;
  s.IC1Filter     = 0;
  s.IC2Polarity   = TIM_ICPOLARITY_RISING;
  s.IC2Selection  = TIM_ICSELECTION_DIRECTTI;
  s.IC2Prescaler  = TIM_ICPSC_DIV1;
  s.IC2Filter     = 0;

  for (int i = 0; i < 4; i++)
  {
    /* C 口（TIM3，RL）用中等输入滤波（4），高速时抑制毛刺但保留边沿 */
    if (enc_htim[i]->Instance == TIM3)
    {
      s.IC1Filter = 4U;
      s.IC2Filter = 4U;
    }
    else
    {
      s.IC1Filter = 0U;
      s.IC2Filter = 0U;
    }
    if (HAL_TIM_Encoder_Init(enc_htim[i], &s) != HAL_OK)
    {
      Error_Handler();
    }
    HAL_TIM_Encoder_Start(enc_htim[i], TIM_CHANNEL_ALL);
  }
}

int32_t encoder_get_count(uint8_t idx)
{
  int32_t v;
  if (idx >= 4) { return 0; }
  v = (int32_t)(int16_t)__HAL_TIM_GET_COUNTER(enc_htim[idx]);
  /* B 口(FR)、C 口(RL) 驱动方向取反过，读数同步取负 */
  if (idx == 1 || idx == 2) { v = -v; }
  return v;
}

void encoder_update(uint16_t dt_ms)
{
  float dt_s = (float)dt_ms / 1000.0f;

  for (int i = 0; i < 4; i++)
  {
    int32_t c     = encoder_get_count(i);
    int32_t delta = c - last_count[i];
    last_count[i] = c;

    /* delta 是电机轴计数，除以输出轴每圈计数得到轮子转数 */
    float wheel_rev = (float)delta / counts_per_wheel_rev;
    speed_mms[i] = wheel_rev / dt_s * (WHEEL_DIAMETER_MM * 3.14159265358979f);
  }
}

float encoder_get_speed_mms(uint8_t idx)
{
  if (idx >= 4) { return 0.0f; }
  return speed_mms[idx];
}
