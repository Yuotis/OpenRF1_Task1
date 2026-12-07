/**
 ******************************************************************************
 * @file    bsp_ps2.c
 * @brief   PS2 手柄软件 SPI（位操作）
 *
 *  引脚：DAT=PC10(输入) CMD=PC11(输出) CLK=PA12(输出) CS=PD2(输出,低有效)
 *
 *  时序（参照 PS2X 库）：
 *    1) CS 拉低
 *    2) 依次发送 0x01 0x42 0x00...0x00（共 9 字节）
 *    3) 每字节：bit0->bit7 逐位，先放 CMD，再 CLK 高->低，下降沿后读 DAT
 *    4) CS 拉高
 *  有效判据：第 3 个返回字节 == 0x5A
 ******************************************************************************
 */
#include "main.h"
#include "board_config.h"
#include "bsp_ps2.h"

/* 半周期约 4us（时钟约 125kHz），字节间隔 16us */
#define PS2_CLK_DELAY_US    4
#define PS2_BYTE_DELAY_US   16

static void ps2_delay_us(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = us * (SystemCoreClock / 1000000U);
  while ((uint32_t)(DWT->CYCCNT - start) < ticks)
  {
    /* wait */
  }
}

void ps2_init(void)
{
  GPIO_InitTypeDef g = {0};

  /* 使能 DWT 周期计数器用于微秒延时 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* DAT 输入上拉 */
  g.Pin  = PS2_DAT_PIN;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PS2_DAT_PORT, &g);

  /* CMD / CLK / CS 推挽输出 */
  g.Pin   = PS2_CMD_PIN;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(PS2_CMD_PORT, &g);

  g.Pin = PS2_CLK_PIN;
  HAL_GPIO_Init(PS2_CLK_PORT, &g);

  g.Pin = PS2_CS_PIN;
  HAL_GPIO_Init(PS2_CS_PORT, &g);

  HAL_GPIO_WritePin(PS2_CMD_PORT, PS2_CMD_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(PS2_CLK_PORT, PS2_CLK_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(PS2_CS_PORT,  PS2_CS_PIN,  GPIO_PIN_SET);
}

static uint8_t ps2_byte(uint8_t tx)
{
  uint8_t rx = 0;

  for (uint8_t i = 0; i < 8; i++)
  {
    /* 放 CMD bit */
    HAL_GPIO_WritePin(PS2_CMD_PORT, PS2_CMD_PIN,
                      (tx & (1u << i)) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* 时钟高 -> 低，下降沿后读 DAT */
    HAL_GPIO_WritePin(PS2_CLK_PORT, PS2_CLK_PIN, GPIO_PIN_SET);
    ps2_delay_us(PS2_CLK_DELAY_US);
    HAL_GPIO_WritePin(PS2_CLK_PORT, PS2_CLK_PIN, GPIO_PIN_RESET);
    ps2_delay_us(PS2_CLK_DELAY_US);

    if (HAL_GPIO_ReadPin(PS2_DAT_PORT, PS2_DAT_PIN) != GPIO_PIN_RESET)
    {
      rx |= (uint8_t)(1u << i);
    }
  }

  HAL_GPIO_WritePin(PS2_CMD_PORT, PS2_CMD_PIN, GPIO_PIN_SET);
  ps2_delay_us(PS2_BYTE_DELAY_US);

  return rx;
}

uint8_t ps2_read(ps2_state_t *st)
{
  uint8_t d[9];

  HAL_GPIO_WritePin(PS2_CS_PORT, PS2_CS_PIN, GPIO_PIN_RESET);

  d[0] = ps2_byte(0x01);
  d[1] = ps2_byte(0x42);
  d[2] = ps2_byte(0x00);
  d[3] = ps2_byte(0x00);
  d[4] = ps2_byte(0x00);
  d[5] = ps2_byte(0x00);
  d[6] = ps2_byte(0x00);
  d[7] = ps2_byte(0x00);
  d[8] = ps2_byte(0x00);

  HAL_GPIO_WritePin(PS2_CS_PORT, PS2_CS_PIN, GPIO_PIN_SET);
  ps2_delay_us(50);

  if (d[2] != 0x5A)     /* 无手柄时 DAT 恒为高，d[2] 会是 0xFF */
  {
    st->valid = 0;
    return 0;
  }

  st->valid    = 1;
  st->buttons[0] = (uint8_t)~d[3];   /* PS2 按键低电平有效，反转后 1=按下 */
  st->buttons[1] = (uint8_t)~d[4];
  st->rx = d[5];
  st->ry = d[6];
  st->lx = d[7];
  st->ly = d[8];

  return 1;
}
