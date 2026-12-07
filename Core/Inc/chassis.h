/**
 ******************************************************************************
 * @file    chassis.h
 * @brief   麦克纳姆轮底盘：逆运动学 + 斜坡 + 归一化
 *
 *  速度约定（单位 mm/s）：
 *    vx > 0  前进
 *    vy > 0  左移
 *    w  > 0  左转（逆时针）
 ******************************************************************************
 */
#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "board_config.h"

void chassis_init(void);
void chassis_set_command(float vx_mms, float vy_mms, float w_mms);
void chassis_stop(void);
void chassis_tick(void);     /* 1kHz 周期调用：斜坡 + 输出 PWM */

#endif /* __CHASSIS_H */
