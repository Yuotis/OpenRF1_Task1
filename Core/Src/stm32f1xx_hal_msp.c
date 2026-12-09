/**
 ******************************************************************************
 * @file    stm32f1xx_hal_msp.c
 * @brief   外设底层初始化（时钟、引脚）
 *
 *  OpenRF1 引脚汇总：
 *    电机 PWM : TIM1 CH1(PA8) CH2N(PB0) CH3N(PB1) CH4(PA11)
 *              TIM8 CH1(PC6) CH2(PC7) CH3(PC8) CH4(PC9)
 *    编码器   : TIM2 CH1/CH2(PA15/PB3)  TIM3(PA6/PA7)
 *              TIM4(PB6/PB7)            TIM5(PA0/PA1)
 *    串口     : USART1 PA9/PA10
 *    电池ADC  : ADC1 CH13 (PC3)
 ******************************************************************************
 */
#include "main.h"

void HAL_MspInit(void)
{
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();

  /* 关 JTAG、只留 SWD，释放 PA15/PB3（TIM2 编码器要用） */
  __HAL_AFIO_REMAP_SWJ_NOJTAG();
}

/* ------------------------------ UART ------------------------------ */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
  GPIO_InitTypeDef g = {0};

  if (huart->Instance == USART1)
  {
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA9 = TX */
    g.Pin   = GPIO_PIN_9;
    g.Mode  = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    /* PA10 = RX */
    g.Pin  = GPIO_PIN_10;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &g);

    /* NVIC */
    HAL_NVIC_SetPriority(USART1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  }
}

/* ------------------------------ TIM PWM（电机） ------------------------------ */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
  GPIO_InitTypeDef g = {0};

  if (htim->Instance == TIM1)
  {
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PA8=CH1, PA11=CH4（主输出） */
    g.Mode  = GPIO_MODE_AF_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;

    g.Pin = GPIO_PIN_8;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_11;
    HAL_GPIO_Init(GPIOA, &g);

    /* PB0=CH2N, PB1=CH3N（互补输出） */
    g.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &g);
  }
  else if (htim->Instance == TIM8)
  {
    __HAL_RCC_TIM8_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    g.Pin   = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode  = GPIO_MODE_AF_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOC, &g);
  }
}

/* ------------------------------ TIM 编码器 ------------------------------ */
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
  GPIO_InitTypeDef g = {0};

  g.Mode  = GPIO_MODE_INPUT;
  g.Pull  = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;

  if (htim->Instance == TIM2)
  {
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PA15/PB3 默认是 JTDI/JTDO，必须：
       1) SWJ_NOJTAG 释放引脚（HAL_MspInit 已做）
       2) TIM2 部分重映射 1，把 CH1/CH2 从 PA0/PA1 挪到 PA15/PB3 */
    __HAL_AFIO_REMAP_TIM2_PARTIAL_1();

    g.Pin = GPIO_PIN_15;                 /* PA15 = TIM2_CH1 */
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_3;                  /* PB3  = TIM2_CH2 */
    HAL_GPIO_Init(GPIOB, &g);
  }
  else if (htim->Instance == TIM3)
  {
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;     /* PA6/PA7 */
    HAL_GPIO_Init(GPIOA, &g);
  }
  else if (htim->Instance == TIM4)
  {
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;     /* PB6/PB7 */
    HAL_GPIO_Init(GPIOB, &g);
  }
  else if (htim->Instance == TIM5)
  {
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    g.Pin = GPIO_PIN_0 | GPIO_PIN_1;     /* PA0/PA1 */
    HAL_GPIO_Init(GPIOA, &g);
  }
}

/* ------------------------------ ADC（电池电压） ------------------------------ */
void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
  GPIO_InitTypeDef g = {0};

  if (hadc->Instance == ADC1)
  {
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    g.Pin  = GPIO_PIN_3;                 /* PC3 = ADC1_IN13 */
    g.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOC, &g);
  }
}
