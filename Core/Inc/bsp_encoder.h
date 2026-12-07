/**
 ******************************************************************************
 * @file    bsp_encoder.h
 * @brief   四路霍尔编码器读取（TIM2/3/4/5 编码器模式）
 ******************************************************************************
 */
#ifndef __BSP_ENCODER_H
#define __BSP_ENCODER_H

#include "board_config.h"

void encoder_init(void);
int32_t encoder_get_count(uint8_t idx);        /* 累计计数（有符号） */
void encoder_update(uint16_t dt_ms);           /* 周期调用，内部算速度 */
float encoder_get_speed_mms(uint8_t idx);      /* 轮速 mm/s */

#endif /* __BSP_ENCODER_H */
