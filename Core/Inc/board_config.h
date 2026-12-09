/**
 ******************************************************************************
 * @file    board_config.h
 * @brief   OpenRF1 底盘任务一 —— 全部可调参数与引脚集中在这里
 *
 *  本文件是唯一需要你按实际情况修改的"参数表"：
 *    - 轮径 / 减速比 / 编码器线数
 *    - 速度 / 加速度上限
 *    - 各轮方向与速度补偿（校准用）
 *    - 电机口与轮子的对应关系
 ******************************************************************************
 */
#ifndef __BOARD_CONFIG_H
#define __BOARD_CONFIG_H

#include "stm32f1xx_hal.h"

/* ==================== 车辆 / 电机参数（按实测修改） ==================== */
#define WHEEL_DIAMETER_MM       80.0f    /* 轮子直径 mm，量一下改这里 */
#define GEAR_RATIO              30       /* 减速比 1:30（友辉 JGB520 手册），铭牌为准 */
#define ENCODER_LINES           13       /* 编码器线数：11 或 13，手转一圈数脉冲实测 */
/* 输出轴每圈计数 = ENCODER_LINES * 4 * GEAR_RATIO */

#define MAX_SPEED_MM_S          800.0f   /* 最大线速度 mm/s */
#define MAX_ACCEL_MM_S2         2000.0f  /* 最大加速度 mm/s^2（斜坡斜率） */
#define ROT_TERM_SCALE          1.0f     /* 旋转项缩放系数，按需调 */

/* ==================== PWM ==================== */
#define PWM_FREQ_HZ             20000U
#define PWM_PERIOD              3599U    /* 72MHz / (3599+1) = 20kHz */
#define PWM_MAX                 3599U
#define MOTOR_DEADZONE          200U     /* 电机启动死区（占空比刻度），实测调小/调大 */

/* ==================== 速度环 PID ==================== */
#define SPEED_LOOP_ENABLE       1       /* 1=速度闭环  0=开环(斜坡+trim) */
#define KP_SPEED                2.5f    /* P：占空比 / (mm/s) 误差 */
#define KI_SPEED                0.35f   /* I：占空比 / (mm 累积误差) */
#define KD_SPEED                0.0f    /* D：一般保持 0，编码器噪声大会抖 */
#define FF_SPEED                1.00f   /* 前馈系数：先给基础占空比，PID 修正 */
#define PID_INT_LIMIT           1500.0f /* 积分限幅（防饱和） */
#define PID_OUT_LIMIT           3599.0f /* 输出限幅 */

/* 每轮是否使用速度闭环（0 = 开环，仅前馈） */
#define USE_PID_FL  1
#define USE_PID_FR  1
#define USE_PID_RL  0     /* C 口编码器只有单相，方向无法判定，用开环 */
#define USE_PID_RR  1

/* ==================== 轮子 <-> 电机口 映射 ==================== */
/* FL=左前 FR=右前 RL=左后 RR=右后
 * 0=CN8(A)  1=CN9(B)  2=CN10(C)  3=CN11(D)
 * 若插线顺序不同，改下面的数字即可 */
#define IDX_FL  0
#define IDX_FR  1
#define IDX_RL  2
#define IDX_RR  3

/* 各轮方向校准：某个轮子转反了，把对应项改成 -1 */
#define DIR_FL   1
#define DIR_FR   -1     /* B 口电机线/驱动极性相反 */
#define DIR_RL   -1     /* C 口（开环）方向相反 */
#define DIR_RR   1

/* 各轮速度补偿系数（FF 前馈与开环共用）：实测初值，换电机/换电池后重调 */
#define TRIM_FL  1.10f
#define TRIM_FR  1.05f
#define TRIM_RL  3.00f   /* C 口为 5kHz 软件 PWM，按实测重标定 */
#define TRIM_RR  1.15f

/* 横移 / 旋转方向整体翻转（若左移变成右移、左转变成右转，改成 1） */
#define INVERT_VY  0
#define INVERT_W   0

/* ==================== 电机口引脚（OpenRF1 原理图实测，勿改） ==================== */
/* 6P 口线序：1=M-  2=5V  3=A  4=B  5=GND  6=M+（松甲官方手册） */
/* --- 电机 A (CN8)  : PWM PC6/PC7 (TIM8_CH1/CH2)，编码器 PA0/PA1 (TIM5) --- */
#define M_A_PWM_CH_A   TIM_CHANNEL_1
#define M_A_PWM_CH_B   TIM_CHANNEL_2
/* --- 电机 B (CN9)  : PWM PC8/PC9 (TIM8_CH3/CH4)，编码器 PB6/PB7 (TIM4) --- */
#define M_B_PWM_CH_A   TIM_CHANNEL_3
#define M_B_PWM_CH_B   TIM_CHANNEL_4
/* --- 电机 C (CN10) : PWM PB0/PB1 (TIM1_CH2N/CH3N)，编码器 PA6/PA7 (TIM3) --- */
#define M_C_PWM_CH_A   TIM_CHANNEL_2    /* CH2N -> PB0 */
#define M_C_PWM_CH_B   TIM_CHANNEL_3    /* CH3N -> PB1 */
/* --- 电机 D (CN11) : PWM PA8/PA11 (TIM1_CH1/CH4)，编码器 PA15/PB3 (TIM2) --- */
#define M_D_PWM_CH_A   TIM_CHANNEL_1
#define M_D_PWM_CH_B   TIM_CHANNEL_4

/* ==================== PS2 手柄（板上母座，勿改） ==================== */
#define PS2_DAT_PORT  GPIOC
#define PS2_DAT_PIN   GPIO_PIN_10        /* DI/DAT：输入 */
#define PS2_CMD_PORT  GPIOC
#define PS2_CMD_PIN   GPIO_PIN_11        /* DO/CMD：输出 */
#define PS2_CLK_PORT  GPIOA
#define PS2_CLK_PIN   GPIO_PIN_12        /* CLK：输出 */
#define PS2_CS_PORT   GPIOD
#define PS2_CS_PIN    GPIO_PIN_2         /* CS：输出（低有效） */

/* ==================== 其他板载外设 ==================== */
#define LED_PORT      GPIOC
#define LED_PIN       GPIO_PIN_4         /* 工作灯，低电平点亮 */
#define BUZZER_PORT   GPIOC
#define BUZZER_PIN    GPIO_PIN_5         /* 蜂鸣器，高电平响 */
#define KEY_PORT      GPIOB
#define KEY_PIN       GPIO_PIN_2         /* 按键，低电平按下 */

#endif /* __BOARD_CONFIG_H */
