/**
 ******************************************************************************
 * @file    chassis.h
 * @brief   麦克纳姆轮底盘：逆运动学 + 目标斜坡 + 速度环 PID
 *
 *  速度约定（单位 mm/s）：
 *    vx > 0  前进
 *    vy > 0  左移
 *    w  > 0  左转（逆时针）
 *
 *  两个周期调用：
 *    chassis_tick()        1kHz  逆运动学 + 目标斜坡（开环模式时直接输出 PWM）
 *    chassis_speed_loop()  100Hz 每轮速度环 PID -> PWM（仅闭环模式有效）
 ******************************************************************************
 */
#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "board_config.h"

void chassis_init(void);
void chassis_set_command(float vx_mms, float vy_mms, float w_mms);
void chassis_stop(void);
void chassis_tick(void);         /* 1kHz */
void chassis_speed_loop(void);   /* 100Hz，速度闭环 */
float chassis_get_ref(uint8_t idx);   /* 调试：当前目标速度 mm/s */
void  chassis_set_trim(uint8_t idx, float v);  /* 运行时设置前馈补偿 */

#endif /* __CHASSIS_H */
