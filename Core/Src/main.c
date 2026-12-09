/**
 ******************************************************************************
 * @file    main.c
 * @brief   OpenRF1 任务一：四驱麦轮 + 编码器 + PS2 手柄 + 串口命令
 *
 *  控制源优先级：
 *    - 默认 PS2 手柄接管
 *    - 串口发 F/B/L/R/T/S 会切到串口模式
 *    - 串口发 P 重新交给 PS2
 *    - PS2 掉线 500ms 自动停车
 *
 *  串口命令（115200 8N1，Type-C 直连板载 CH340）：
 *    F <mm/s> 前进      B <mm/s> 后退
 *    L <mm/s> 左移      R <mm/s> 右移
 *    T <mm/s> 左转      S 停车
 *    V 打印状态         P PS2 接管
 ******************************************************************************
 */
#include "main.h"
#include "board_config.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_ps2.h"
#include "chassis.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

UART_HandleTypeDef huart1;
ADC_HandleTypeDef  hadc1;

static void SystemClock_Config(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_GPIO_Init(void);
static void process_command(char *line);
static void apply_ps2(const ps2_state_t *ps2);
static void print_status(void);

/* ---- 串口行缓冲 ---- */
static char     rx_line[32];
static uint8_t  rx_idx = 0;
static volatile uint8_t line_ready = 0;
static uint8_t  rx_byte;

static uint8_t ps2_enabled = 1;   /* 1=PS2 接管 */
static uint8_t gear        = 0;   /* 0=低速 1=高速 */
static uint8_t direct_mode = 0;   /* 1=直接电机模式（诊断用，绕过底盘） */
static volatile uint32_t dbg_1k = 0;   /* 1kHz 任务执行次数 */
static volatile uint32_t dbg_100 = 0;  /* 100Hz 任务执行次数 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  motor_init();
  encoder_init();
  ps2_init();
  chassis_init();

  /* 开机提示 */
  printf("\r\n========================================\r\n");
  printf("  OpenRF1 Task1: 4WD Mecanum + PS2 + PID\r\n");
  printf("  cmds: F/B/L/R/T <mm/s> | S stop | V status | P ps2\r\n");
  printf("========================================\r\n");

  /* 短促蜂鸣表示上电完成 */
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET);
  HAL_Delay(80);
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);

  /* 启动串口接收中断 */
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

  /* 诊断：打印定时器状态，确认 PWM/编码器外设配置 */
  printf("TIM1 CR1=%X BDTR=%X CCER=%X CNT=%u\r\n",
         (unsigned)TIM1->CR1, (unsigned)TIM1->BDTR,
         (unsigned)TIM1->CCER, (unsigned)TIM1->CNT);
  printf("TIM8 CR1=%X BDTR=%X CCER=%X CNT=%u\r\n",
         (unsigned)TIM8->CR1, (unsigned)TIM8->BDTR,
         (unsigned)TIM8->CCER, (unsigned)TIM8->CNT);
  printf("ENC  T2=%d T3=%d T4=%d T5=%d\r\n",
         (int)(int16_t)TIM2->CNT, (int)(int16_t)TIM3->CNT,
         (int)(int16_t)TIM4->CNT, (int)(int16_t)TIM5->CNT);
  printf("T2 CR1=%X SMCR=%X CCMR1=%X CCER=%X\r\n",
         (unsigned)TIM2->CR1, (unsigned)TIM2->SMCR,
         (unsigned)TIM2->CCMR1, (unsigned)TIM2->CCER);
  printf("T3 CR1=%X SMCR=%X CCMR1=%X CCER=%X\r\n",
         (unsigned)TIM3->CR1, (unsigned)TIM3->SMCR,
         (unsigned)TIM3->CCMR1, (unsigned)TIM3->CCER);
  printf("T4 CR1=%X SMCR=%X CCMR1=%X CCER=%X\r\n",
         (unsigned)TIM4->CR1, (unsigned)TIM4->SMCR,
         (unsigned)TIM4->CCMR1, (unsigned)TIM4->CCER);
  printf("T5 CR1=%X SMCR=%X CCMR1=%X CCER=%X\r\n",
         (unsigned)TIM5->CR1, (unsigned)TIM5->SMCR,
         (unsigned)TIM5->CCMR1, (unsigned)TIM5->CCER);

  uint32_t t1ms   = HAL_GetTick();
  uint32_t t10ms  = HAL_GetTick();
  uint32_t t20ms  = HAL_GetTick();
  uint32_t t500ms = HAL_GetTick();

  ps2_state_t ps2;
  memset(&ps2, 0, sizeof(ps2));
  uint8_t ps2_miss = 0;

  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* 1kHz 底盘控制（斜坡 + 输出），直接模式时绕过 */
    if ((uint32_t)(now - t1ms) >= 1U) { t1ms = now; dbg_1k++; if (!direct_mode) { chassis_tick(); } }

    /* 100Hz 测速 + 速度环 */
    if ((uint32_t)(now - t10ms) >= 10U) { t10ms = now; dbg_100++; encoder_update(10); if (!direct_mode) { chassis_speed_loop(); } }

    /* 50Hz PS2 轮询 */
    if ((uint32_t)(now - t20ms) >= 20U)
    {
      t20ms = now;
      if (ps2_enabled)
      {
        if (ps2_read(&ps2))
        {
          ps2_miss = 0;
          apply_ps2(&ps2);
        }
        else if (++ps2_miss > 10U)   /* 约 500ms 掉线 -> 停车 */
        {
          chassis_stop();
        }
      }
    }

    /* 500ms 心跳灯 */
    if ((uint32_t)(now - t500ms) >= 500U)
    {
      t500ms = now;
      HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
    }

    /* 串口命令 */
    if (line_ready)
    {
      line_ready = 0;
      process_command(rx_line);
      rx_idx = 0;
    }
  }
}

/* ============================ 控制逻辑 ============================ */

static void apply_ps2(const ps2_state_t *ps2)
{
  int16_t dlx = (int16_t)(ps2->lx) - 128;
  int16_t dly = (int16_t)(ps2->ly) - 128;
  int16_t drx = (int16_t)(ps2->rx) - 128;

  const float DEAD = 8.0f;
  float vx = 0.0f, vy = 0.0f, w = 0.0f;

  /* 左摇杆：上下=前进后退，左右=左右平移 */
  if (dly >  DEAD || dly < -DEAD) { vx =  dly / 127.0f * MAX_SPEED_MM_S; }
  if (dlx >  DEAD || dlx < -DEAD) { vy = -dlx / 127.0f * MAX_SPEED_MM_S; }
  /* 右摇杆：左右=原地旋转 */
  if (drx >  DEAD || drx < -DEAD) { w  = -drx / 127.0f * MAX_SPEED_MM_S; }

  /* L1 低速 / R1 高速 */
  if (ps2->buttons[1] & PSB_L1) { gear = 0; }
  if (ps2->buttons[1] & PSB_R1) { gear = 1; }
  float scale = gear ? 1.0f : 0.5f;

  /* START 急停 */
  if (ps2->buttons[0] & PSB_START) { vx = vy = w = 0.0f; }

  chassis_set_command(vx * scale, vy * scale, w * scale);
}

static void process_command(char *line)
{
  char c = line[0];
  char *p = line + 1;
  int speed = 0;

  while (*p == ' ') { p++; }
  speed = atoi(p);

  if (c == 'P' || c == 'p')
  {
    ps2_enabled = 1;
    printf("[PS2 mode]\r\n");
    return;
  }

  /* 其他命令都切到串口模式 */
  ps2_enabled = 0;

  switch (c)
  {
    case 'F': case 'f': chassis_set_command( speed, 0, 0); break;  /* 前进 */
    case 'B': case 'b': chassis_set_command(-speed, 0, 0); break;  /* 后退 */
    case 'L': case 'l': chassis_set_command(0,  speed, 0); break;  /* 左移 */
    case 'R': case 'r': chassis_set_command(0, -speed, 0); break;  /* 右移 */
    case 'T': case 't': chassis_set_command(0, 0,  speed); break;  /* 左转 */
    case 'S': case 's': direct_mode = 0; chassis_stop(); motor_all_stop(); break;
    case 'V': case 'v': print_status(); break;
    case 'E': case 'e':   /* 诊断：打印四路编码器原始计数 */
      printf("enc FL=%d FR=%d RL=%d RR=%d\r\n",
             (int)encoder_get_count(IDX_FL), (int)encoder_get_count(IDX_FR),
             (int)encoder_get_count(IDX_RL), (int)encoder_get_count(IDX_RR));
      break;
    case 'M': case 'm':   /* 诊断：直接给某路电机占空比，绕过底盘 */
    {
      char *q = p;
      int idx = atoi(q);
      while (*q >= '0' && *q <= '9') { q++; }
      while (*q == ' ') { q++; }
      int duty = atoi(q);
      if (idx < 0) { idx = 0; }
      if (idx > 3) { idx = 3; }
      if (duty >  (int)PWM_MAX) { duty =  (int)PWM_MAX; }
      if (duty < -(int)PWM_MAX) { duty = -(int)PWM_MAX; }
      direct_mode = 1;
      motor_all_stop();
      motor_set_duty((uint8_t)idx, duty);
      printf("[direct] M%d duty=%d\r\n", idx, duty);
      break;
    }
    case 'N': case 'n':   /* 诊断：互补驱动某路电机（两个输入都出 PWM） */
    {
      char *q = p;
      int idx = atoi(q);
      while (*q >= '0' && *q <= '9') { q++; }
      while (*q == ' ') { q++; }
      int duty = atoi(q);
      if (idx < 0) { idx = 0; }
      if (idx > 3) { idx = 3; }
      if (duty > (int)PWM_MAX) { duty = (int)PWM_MAX; }
      if (duty < 0) { duty = 0; }
      direct_mode = 1;
      motor_all_stop();
      motor_set_comp((uint8_t)idx, duty);
      printf("[comp] N%d duty=%d\r\n", idx, duty);
      break;
    }
    case 'K': case 'k':   /* 诊断：对调方向驱动（验证 IN/OUT 对应） */
    {
      char *q = p;
      int idx = atoi(q);
      while (*q >= '0' && *q <= '9') { q++; }
      while (*q == ' ') { q++; }
      int duty = atoi(q);
      if (idx < 0) { idx = 0; }
      if (idx > 3) { idx = 3; }
      if (duty >  (int)PWM_MAX) { duty =  (int)PWM_MAX; }
      if (duty < -(int)PWM_MAX) { duty = -(int)PWM_MAX; }
      direct_mode = 1;
      motor_all_stop();
      motor_set_duty_swap((uint8_t)idx, duty);
      printf("[swap] K%d duty=%d\r\n", idx, duty);
      break;
    }
    case 'Z': case 'z':   /* 自动诊断：按"蜂鸣次数"标记每一段，B 电机测试 */
    {
      direct_mode = 1;
      motor_all_stop();
      printf("[Z] start\r\n");
      for (int v = 0; v < 3; v++)
      {
        /* 蜂鸣 v+1 声，标记第 v+1 段 */
        for (int b = 0; b <= v; b++)
        {
          HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET);
          HAL_Delay(120);
          HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
          HAL_Delay(180);
        }
        HAL_Delay(300);
        if (v == 0)      { motor_set_duty(1,  1500); }
        else if (v == 1) { motor_set_duty(1, -1500); }
        else             { motor_set_comp(1,  1200); }
        printf("[Z] variant %d drive 2.5s\r\n", v + 1);
        HAL_Delay(2500);
        motor_all_stop();
        HAL_Delay(900);
      }
      direct_mode = 0;
      printf("[Z] done\r\n");
      break;
    }
    case 'Y': case 'y':   /* 诊断：打印编码器引脚实时电平 + GPIO 模式寄存器 */
      printf("IDR PA=%04X PB=%04X PC=%04X\r\n",
             (unsigned)GPIOA->IDR, (unsigned)GPIOB->IDR, (unsigned)GPIOC->IDR);
      printf("CRL PA=%08X PB=%08X CRH PA=%08X PB=%08X\r\n",
             (unsigned)GPIOA->CRL, (unsigned)GPIOB->CRL,
             (unsigned)GPIOA->CRH, (unsigned)GPIOB->CRH);
      printf("TICKS 1k=%u 100=%u cnt=%d/%d/%d/%d spd=%d/%d/%d/%d\r\n",
             (unsigned)dbg_1k, (unsigned)dbg_100,
             (int)encoder_get_count(0), (int)encoder_get_count(1),
             (int)encoder_get_count(2), (int)encoder_get_count(3),
             (int)encoder_get_speed_mms(0), (int)encoder_get_speed_mms(1),
             (int)encoder_get_speed_mms(2), (int)encoder_get_speed_mms(3));
      printf("CCR T8=%u/%u/%u/%u T1=%u/%u/%u/%u\r\n",
             (unsigned)TIM8->CCR1, (unsigned)TIM8->CCR2, (unsigned)TIM8->CCR3, (unsigned)TIM8->CCR4,
             (unsigned)TIM1->CCR1, (unsigned)TIM1->CCR2, (unsigned)TIM1->CCR3, (unsigned)TIM1->CCR4);
      break;
    case 'J': case 'j':   /* 诊断：把四个编码器计数器置为 1000，便于观察是否在计数 */
      TIM2->CNT = 1000U;
      TIM3->CNT = 1000U;
      TIM4->CNT = 1000U;
      TIM5->CNT = 1000U;
      printf("CNT set to 1000: T2=%u T3=%u T4=%u T5=%u\r\n",
             (unsigned)TIM2->CNT, (unsigned)TIM3->CNT,
             (unsigned)TIM4->CNT, (unsigned)TIM5->CNT);
      break;
    case 'G': case 'g':   /* 诊断：PB0 高、PB1 低（普通 GPIO），验证 C 口通路 */
    {
      GPIO_InitTypeDef g = {0};
      direct_mode = 1;
      motor_all_stop();
      g.Mode  = GPIO_MODE_OUTPUT_PP;
      g.Speed = GPIO_SPEED_FREQ_HIGH;
      g.Pull  = GPIO_NOPULL;
      g.Pin   = GPIO_PIN_0;
      HAL_GPIO_Init(GPIOB, &g);
      g.Pin   = GPIO_PIN_1;
      HAL_GPIO_Init(GPIOB, &g);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
      printf("[G] PB0=H PB1=L 2s\r\n");
      HAL_Delay(2000);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
      g.Mode = GPIO_MODE_AF_PP;
      g.Pin  = GPIO_PIN_0;
      HAL_GPIO_Init(GPIOB, &g);
      g.Pin  = GPIO_PIN_1;
      HAL_GPIO_Init(GPIOB, &g);
      direct_mode = 0;
      printf("[G] done\r\n");
      break;
    }
    case 'I': case 'i':   /* 诊断：设置 TIM3 输入滤波（0-15） */
    {
      int n = atoi(p);
      if (n < 0) { n = 0; }
      if (n > 15) { n = 15; }
      TIM3->CCMR1 = (TIM3->CCMR1 & ~((uint32_t)0xFFU << 4)) | ((uint32_t)n << 4) | ((uint32_t)n << 12);
      TIM5->CCMR1 = (TIM5->CCMR1 & ~((uint32_t)0xFFU << 4)) | ((uint32_t)n << 4) | ((uint32_t)n << 12);
      printf("[I] TIM3/TIM5 filter=%d\r\n", n);
      break;
    }
    case 'Q': case 'q':   /* set trim online: Q <0-3> <trim*100> */
    {
      char *q = p;
      int idx = atoi(q);
      while (*q >= '0' && *q <= '9') { q++; }
      while (*q == ' ') { q++; }
      int v = atoi(q);
      if (idx < 0) { idx = 0; }
      if (idx > 3) { idx = 3; }
      chassis_set_trim((uint8_t)idx, (float)v / 100.0f);
      printf("[Q] trim[%d]=%d.%02d\r\n", idx, v/100, v%100);
      break;
    }
    case 'C': case 'c':   /* 回到底盘模式 */
      direct_mode = 0;
      motor_all_stop();
      chassis_stop();
      printf("[chassis mode]\r\n");
      break;
    default: break;
  }
}

static void print_status(void)
{
  uint16_t adc = 0;
  uint32_t bat_mv = 0;

  ADC_ChannelConfTypeDef s = {0};
  s.Channel      = ADC_CHANNEL_13;   /* PC3，电池分压 */
  s.Rank         = ADC_REGULAR_RANK_1;
  s.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  HAL_ADC_ConfigChannel(&hadc1, &s);
  HAL_ADC_Start(&hadc1);
  if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
  {
    adc = HAL_ADC_GetValue(&hadc1);
  }
  HAL_ADC_Stop(&hadc1);

  /* 分压 100k/10k -> 1/11，换算成 mV 输出（避免 MicroLIB 不支持 %f） */
  bat_mv = (uint32_t)adc * 3300UL * 11UL / 4095UL;

  printf("batt=%dmV\r\n", (int)bat_mv);
  printf("ref  FL=%d FR=%d RL=%d RR=%d (mm/s)\r\n",
         (int)chassis_get_ref(IDX_FL),
         (int)chassis_get_ref(IDX_FR),
         (int)chassis_get_ref(IDX_RL),
         (int)chassis_get_ref(IDX_RR));
  printf("act  FL=%d FR=%d RL=%d RR=%d (mm/s)\r\n",
         (int)encoder_get_speed_mms(IDX_FL),
         (int)encoder_get_speed_mms(IDX_FR),
         (int)encoder_get_speed_mms(IDX_RL),
         (int)encoder_get_speed_mms(IDX_RR));
}

/* ============================ 外设初始化 ============================ */

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* 工作灯 PC4：低电平点亮 */
  g.Pin   = LED_PIN;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_PORT, &g);
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);

  /* 蜂鸣器 PC5：高电平响 */
  g.Pin = BUZZER_PIN;
  HAL_GPIO_Init(BUZZER_PORT, &g);
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);

  /* 按键 PB2：输入上拉 */
  g.Pin  = KEY_PIN;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY_PORT, &g);
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance          = USART1;
  huart1.Init.BaudRate     = 115200;
  huart1.Init.WordLength   = UART_WORDLENGTH_8B;
  huart1.Init.StopBits     = UART_STOPBITS_1;
  huart1.Init.Parity       = UART_PARITY_NONE;
  huart1.Init.Mode         = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void)
{
  hadc1.Instance                   = ADC1;
  hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode    = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion       = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief 系统时钟：HSE 8MHz -> PLL x9 -> 72MHz
 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                   | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /* ADC 时钟 = 72MHz / 6 = 12MHz（F1 的 ADC 必须 <= 14MHz） */
  __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV6);
}

/* ============================ 串口回调 / printf ============================ */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (rx_byte == '\r' || rx_byte == '\n')
    {
      if (rx_idx > 0)
      {
        rx_line[rx_idx] = 0;
        line_ready = 1;
        rx_idx = 0;
      }
    }
    else if (rx_idx < (uint8_t)(sizeof(rx_line) - 1))
    {
      rx_line[rx_idx++] = rx_byte;
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

/* 重定向 printf 到 USART1（Keil 需勾选 Use MicroLIB） */
#ifdef __GNUC__
int __io_putchar(int ch)
#else
int fputc(int ch, FILE *f)
#endif
{
  (void)f;
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */
