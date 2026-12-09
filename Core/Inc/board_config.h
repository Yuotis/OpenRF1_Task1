/**
 ******************************************************************************
 * @file    board_config.h
 * @brief   OpenRF1 搴曠洏浠诲姟涓€ 鈥斺€?鍏ㄩ儴鍙皟鍙傛暟涓庡紩鑴氶泦涓湪杩欓噷
 ******************************************************************************
 */
#ifndef __BOARD_CONFIG_H
#define __BOARD_CONFIG_H

#include "stm32f1xx_hal.h"

/* ==================== 杞﹁締 / 鐢垫満鍙傛暟 ==================== */
#define WHEEL_DIAMETER_MM       80.0f    /* 杞瓙鐩村緞 mm */
#define GEAR_RATIO              30       /* 鍑忛€熸瘮 1:30 */
#define ENCODER_LINES           13       /* 缂栫爜鍣ㄧ嚎鏁帮紙11 鎴?13锛?*/

#define MAX_SPEED_MM_S          800.0f   /* 鏈€澶х嚎閫熷害 mm/s */
#define MAX_ACCEL_MM_S2         2000.0f  /* 鏈€澶у姞閫熷害 mm/s^2 */
#define ROT_TERM_SCALE          1.0f     /* 鏃嬭浆椤圭缉鏀?*/

/* ==================== PWM ==================== */
#define PWM_FREQ_HZ             20000U
#define PWM_PERIOD              3599U    /* 72MHz/3600 = 20kHz */
#define PWM_MAX                 3599U
#define MOTOR_DEADZONE          200U     /* 寮€鐜鍖鸿ˉ鍋?*/

/* ==================== 閫熷害鐜?PID ==================== */
#define SPEED_LOOP_ENABLE       1        /* 1=闂幆 0=寮€鐜?*/
#define KP_SPEED                2.5f
#define KI_SPEED                0.35f
#define KD_SPEED                0.0f
#define FF_SPEED                1.00f    /* 鍓嶉绯绘暟 */
#define PID_INT_LIMIT           1500.0f
#define PID_OUT_LIMIT           3599.0f

/* 姣忚疆鏄惁闂幆 */
#define USE_PID_FL  1
#define USE_PID_FR  1
#define USE_PID_RL  1
#define USE_PID_RR  1

/* A 鍙ｏ紙FL锛夋鍚戠紪鐮佸櫒涓㈣剦鍐蹭弗閲嶏紝姝ｅ悜鏀圭敤寮€鐜紙鍙嶅悜浠嶉棴鐜級 */
#define FL_FWD_OPEN_LOOP  1

/* ==================== 杞瓙 <-> 鐢垫満鍙?==================== */
#define IDX_FL  0
#define IDX_FR  1
#define IDX_RL  2
#define IDX_RR  3

/* 鏂瑰悜鏍″噯锛氳杞浆鍚戜笌鎸囦护鐩稿弽鏃舵敼鎴?-1 */
#define DIR_FL   1
#define DIR_FR   -1
#define DIR_RL   -1
#define DIR_RR   1

/* 鍓嶉琛ュ伩绯绘暟锛堥棴鐜椂淇濇寔 1.0锛屽惁鍒欏墠棣堜細楗卞拰锛?*/
#define TRIM_FL  1.25f
#define TRIM_FR  1.05f
#define TRIM_RL  1.00f
#define TRIM_RR  1.15f

/* 妯Щ / 鏃嬭浆鏁翠綋缈昏浆 */
#define INVERT_VY  0
#define INVERT_W   0

/* ==================== 缂栫爜鍣ㄨ鏁版柟鍚戣ˉ鍋?==================== */
/* 瀹炴祴鏌愪簺鍙ｆ鍙嶅悜璁℃暟姣斾緥涓嶅悓锛屾寜鏂瑰悜鏀惧ぇ瀹炴祴鍊硷紝浣块棴鐜钩琛?*/
#define MEAS_SCALE_POS_FL  1.00f
#define MEAS_SCALE_NEG_FL  1.00f
#define MEAS_SCALE_POS_FR  1.00f
#define MEAS_SCALE_NEG_FR  1.00f
#define MEAS_SCALE_POS_RL  1.00f
#define MEAS_SCALE_NEG_RL  1.00f
#define MEAS_SCALE_POS_RR  1.00f
#define MEAS_SCALE_NEG_RR  1.00f

/* ==================== 鐢垫満鍙ｅ紩鑴氾紙鍘熺悊鍥惧疄娴嬶級 ==================== */
/* 6P 绾垮簭锛?=M-  2=5V  3=A  4=B  5=GND  6=M+ */
#define M_A_PWM_CH_A   TIM_CHANNEL_1    /* PC6 */
#define M_A_PWM_CH_B   TIM_CHANNEL_2    /* PC7 */
#define M_B_PWM_CH_A   TIM_CHANNEL_3    /* PC8 */
#define M_B_PWM_CH_B   TIM_CHANNEL_4    /* PC9 */
#define M_C_PWM_CH_A   TIM_CHANNEL_2    /* PB0 */
#define M_C_PWM_CH_B   TIM_CHANNEL_3    /* PB1 */
#define M_D_PWM_CH_A   TIM_CHANNEL_1    /* PA8 */
#define M_D_PWM_CH_B   TIM_CHANNEL_4    /* PA11 */

/* ==================== 鍏朵粬 ==================== */
#define SOFT_PIN_SWAP  0   /* 1 = 浜ゆ崲 C 鍙?PB0/PB1 瑙掕壊锛堣瘖鏂敤锛?*/

/* PS2 鎵嬫焺 */
#define PS2_DAT_PORT  GPIOC
#define PS2_DAT_PIN   GPIO_PIN_10
#define PS2_CMD_PORT  GPIOC
#define PS2_CMD_PIN   GPIO_PIN_11
#define PS2_CLK_PORT  GPIOA
#define PS2_CLK_PIN   GPIO_PIN_12
#define PS2_CS_PORT   GPIOD
#define PS2_CS_PIN    GPIO_PIN_2

/* 鏉胯浇澶栬 */
#define LED_PORT      GPIOC
#define LED_PIN       GPIO_PIN_4
#define BUZZER_PORT   GPIOC
#define BUZZER_PIN    GPIO_PIN_5
#define KEY_PORT      GPIOB
#define KEY_PIN       GPIO_PIN_2

#endif /* __BOARD_CONFIG_H */
