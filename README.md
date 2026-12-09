# OpenRF1 Task 1: 4WD Mecanum Chassis with Encoders and PS2 Control

Firmware for the **Songjia OpenRF1 controller board** (STM32F103RCT6) driving a
four-wheel mecanum car with hall-encoder gear motors.

## Features

- 4-channel motor PWM — on-board 4x AT8236 drivers, TIM1/TIM8, 20 kHz,
  sign-magnitude drive (forward / reverse)
- 4-channel hall encoder speed measurement — TIM2/3/4/5 encoder mode, 4x counting
- Per-wheel speed-loop PID (100 Hz, toggleable, anti-windup + output clamp)
- Mecanum inverse kinematics + acceleration ramp + normalization
- PS2 gamepad control (bit-banged SPI on board-mounted connector)
- UART command line over the on-board CH340 (Type-C, 115200 8N1)
- Battery voltage monitoring (ADC1 CH13, PC3)
- Watchdog-style safety: auto-stop if the PS2 link is lost for ~500 ms

## Hardware Connections

| Device | Connect to |
|---|---|
| Motor A (with encoder) | CN8 (6-pin: A/B, 5V, GND, M+, M-) |
| Motor B | CN9 |
| Motor C | CN10 |
| Motor D | CN11 |
| Battery 12V | DC-005 barrel jack (check polarity!) |
| PC | Type-C (CH340) |
| PS2 receiver | on-board PS2 socket |

> Check the 6-pin order with a multimeter before powering up:
> pins 1/2 = encoder A/B, pin 3 = 5V, pin 4 = GND, pins 5/6 = motor.
> Reversing 5V into the wrong pin can destroy the encoder.

## Pin Map (from the OpenRF1 schematic, already coded)

| Motor port | PWM (IN1/IN2) | Encoder |
|---|---|---|
| A (CN8) | PA8 (TIM1_CH1) / PB0 (TIM1_CH2N) | PA0/PA1 (TIM5) |
| B (CN9) | PC6/PC7 (TIM8_CH1/2) | PB6/PB7 (TIM4) |
| C (CN10) | PC8/PC9 (TIM8_CH3/4) | PA6/PA7 (TIM3) |
| D (CN11) | PA11 (TIM1_CH4) / PB1 (TIM1_CH3N) | PA15/PB3 (TIM2) |

PS2: DAT = PC10, CMD = PC11, CLK = PA12, CS = PD2.

## Build (Keil MDK 5)

1. Open `MDK-ARM/OpenRF1.uvprojx`;
2. Make sure **Use MicroLIB** is checked (`Options for Target → Target`);
3. Device is already set to STM32F103RC (256 KB Flash / 48 KB RAM);
4. Press F7; output hex is `MDK-ARM/OpenRF1/OpenRF1.hex`.

Requires the `Keil.STM32F1xx_DFP` pack (2.4.1 or newer).

## Download

### Option A: USB serial (no ST-Link needed)

The board has a CH340 plus an auto-download circuit (DTR/RTS -> BOOT0/RESET):

1. Install the CH340 driver;
2. Use **FlyMcu** or **STM32CubeProgrammer (UART mode)**;
3. Select the CH340 COM port, 115200 baud;
4. Enable "DTR low reset, RTS high bootloader" (or the equivalent);
5. Select the hex file and download.

If auto-download fails, do it manually: set BOOT0 = 1 → press reset → download →
set BOOT0 = 0 → press reset.

### Option B: ST-Link (SWD)

Connect to CN12 (4-pin: 3.3V / SWDIO / SWCLK / GND).

## UART Commands

| Command | Action |
|---|---|
| `F 800` | forward at 800 mm/s |
| `B 800` | backward |
| `L 600` | strafe left |
| `R 600` | strafe right |
| `T 300` | rotate left in place |
| `S` | stop |
| `V` | print battery voltage + target/actual wheel speeds |
| `P` | hand control back to the PS2 gamepad |

## PS2 Gamepad

- Plug in the receiver and press the gamepad **MODE button until the red LED
  lights** (analog mode; otherwise the sticks stay at center);
- Left stick: up/down = forward/backward, left/right = strafe;
- Right stick: left/right = rotate in place;
- L1 = low speed gear, R1 = high speed gear, START = emergency stop.

## First Power-On Checklist

1. Power from Type-C only: banner prints, buzzer beeps, heartbeat LED blinks;
2. Send `V` and check battery voltage (a full 3S LiPo reads ~12600 mV);
3. Connect one motor and try `F 300` / `B 300`;
4. Send `V` while spinning a wheel by hand to verify encoder direction;
5. Connect all four motors, test forward / strafe / rotate;
6. Calibrate (see below).

## Calibration

Everything lives in `Core/Inc/board_config.h`:

| Symptom | Fix |
|---|---|
| One wheel spins backward | set that wheel's `DIR_FL/FR/RL/RR` to `-1` |
| Strafe / rotation direction reversed | set `INVERT_VY` / `INVERT_W` to `1` |
| Drifts while driving straight | trim `TRIM_FL/FR/RL/RR` (0.9 ~ 1.1) |
| Jerky start | adjust `MOTOR_DEADZONE` and `MAX_ACCEL_MM_S2` |
| Reported speed wrong | measure `WHEEL_DIAMETER_MM` and `ENCODER_LINES` |

## Speed-Loop PID

Since v1.1 each wheel has its own speed loop. With `SPEED_LOOP_ENABLE = 1` the
PWM is computed by a PID controller from the encoder feedback (`ref` vs `act`
in the `V` output), so all four wheels really reach the commanded speed
regardless of battery voltage and friction.

Tuning (all in `board_config.h`):

1. `KD = 0`, `KI = 0`, raise `KP` (default 2.0) until the wheel follows the
   command, then back off slightly if it buzzes;
2. Raise `KI` (default 0.05) to remove steady-state error
   (e.g. commanded 500 but `act` stuck at 480); halve it if it overshoots;
3. Keep `KD = 0` — encoder noise makes the D term jitter;
4. `PID_INT_LIMIT` prevents integral windup (wheel stalled → no launch later).

Set `SPEED_LOOP_ENABLE = 0` to fall back to the v1.0 open-loop behavior
(ramp + trim). In PID mode `MOTOR_DEADZONE` is ignored (the integrator handles
low speed), and `TRIM_xx` no longer applies.

## Hardware Findings, Verified on the Real Board

1. **AT8236 needs locked anti-phase drive** — driving only one input (the other
   held low) does not turn the motor; both inputs must switch (one high while
   the other is low). `motor_set_duty()` does this automatically.
2. **TIM1 CH2N/CH3N (PB0/PB1) never output** even with `CC2NE/CC3NE` set and
   MOE = 1 (verified by register dumps and a plain-GPIO test). The C port is
   therefore driven by a **software PWM on PB0/PB1** (2 kHz, 100 steps, TIM6
   interrupt). Ports A/B/D use hardware PWM normally.
3. **Encoder counters stayed 0 because `htim->Init` was never filled** —
   `HAL_TIM_Encoder_Init()` calls `TIM_Base_SetConfig(htim->Init)`; with
   ARR = 0 the counter cannot count. Fixed by setting `Period = 0xFFFF` etc.
4. **PA15/PB3 are JTAG pins** — both `SWJ_NOJTAG()` and
   `__HAL_AFIO_REMAP_TIM2_PARTIAL_1()` are required.
5. **Motor/encoder connector order** (board side, per the vendor manual):
   `1 = M-  2 = 5V  3 = A  4 = B  5 = GND  6 = M+`. Third-party motor cables
   may use a different order — verify before plugging in.
6. Supply: 12 V / 5 A or more (or a 3S pack). A 1.5 A bench adapter sags to
   ~9 V and stalls the motors when all four run.

## Diagnostic Commands

| Command | Meaning |
|---|---|
| `M <0-3> <duty>` | drive one motor directly (sign-magnitude), duty ±3599 |
| `N <0-3> <duty>` | drive one motor with complementary PWM |
| `K <0-3> <duty>` | same as `M` with channels swapped |
| `G` | drive PB0 high / PB1 low for 2 s (C-port path test) |
| `J` | preset all encoder counters to 1000 |
| `E` | print raw encoder counts |
| `Y` | dump IDR / GPIO CRL+CRH / task counters / CCR registers |

## Directory Layout

```
OpenRF1_Task1/
├─ Core/Inc/   headers (board_config.h is the tuning table)
├─ Core/Src/   main / bsp_motor / bsp_encoder / bsp_ps2 / chassis / msp / it
├─ Drivers/    STM32F1 HAL + CMSIS
├─ MDK-ARM/    Keil project + startup file
└─ README.md
```

## Roadmap

- Servo PWM (task 1 requirement): PC13/14/15 + PC0/1/2 via software PWM,
  add `bsp_servo.c` without touching existing modules;
- Task 2 (CAN stepper lead-screw): requires an external TJA1050 module on
  PB8/PB9 (trades two line-tracking inputs).
