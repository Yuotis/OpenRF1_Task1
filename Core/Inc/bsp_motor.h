/**
 ******************************************************************************
 * @file    bsp_motor.h
 * @brief   四路电机 PWM 驱动（AT8236，符号-幅值方式）
 ******************************************************************************
 */
#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#include "board_config.h"

void motor_init(void);
/* duty 范围 [-PWM_MAX, +PWM_MAX]，正负表示方向 */
void motor_set_duty(uint8_t idx, int32_t duty);
/* 互补驱动：两个输入都输出 PWM（差动），duty 0~PWM_MAX */
void motor_set_comp(uint8_t idx, int32_t duty);
/* 诊断用：正负方向与默认相反（验证 IN1/IN2 对应关系） */
void motor_set_duty_swap(uint8_t idx, int32_t duty);
void motor_all_stop(void);

#endif /* __BSP_MOTOR_H */
