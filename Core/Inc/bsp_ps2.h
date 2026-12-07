/**
 ******************************************************************************
 * @file    bsp_ps2.h
 * @brief   PS2 手柄驱动（软件 SPI 位操作）
 *
 *  说明：
 *    - 数据帧 9 字节，约 250kHz，需模拟（非模拟）模式；
 *    - 摇杆必须先按手柄 MODE 键切到模拟模式（红灯亮），否则摇杆恒为 0x80；
 *    - buttons 各位 = 1 表示按下（已把 PS2 的低电平有效反转）。
 ******************************************************************************
 */
#ifndef __BSP_PS2_H
#define __BSP_PS2_H

#include <stdint.h>

typedef struct {
  uint8_t valid;         /* 本帧是否有效 */
  uint8_t buttons[2];    /* 按键位掩码（见下面 PSB_ 定义） */
  uint8_t lx, ly;        /* 左摇杆 X/Y，0~255，中位 128 */
  uint8_t rx, ry;        /* 右摇杆 X/Y，0~255，中位 128 */
} ps2_state_t;

void ps2_init(void);
uint8_t ps2_read(ps2_state_t *st);   /* 返回 1=有效 */

/* buttons[0] */
#define PSB_SELECT   (1u<<0)
#define PSB_L3       (1u<<1)
#define PSB_R3       (1u<<2)
#define PSB_START    (1u<<3)
#define PSB_UP       (1u<<4)
#define PSB_RIGHT    (1u<<5)
#define PSB_DOWN     (1u<<6)
#define PSB_LEFT     (1u<<7)

/* buttons[1] */
#define PSB_L2       (1u<<0)
#define PSB_R2       (1u<<1)
#define PSB_L1       (1u<<2)
#define PSB_R1       (1u<<3)
#define PSB_TRIANGLE (1u<<4)
#define PSB_CIRCLE   (1u<<5)
#define PSB_CROSS    (1u<<6)
#define PSB_SQUARE   (1u<<7)

#endif /* __BSP_PS2_H */
