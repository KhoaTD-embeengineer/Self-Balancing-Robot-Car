# Self-Balancing Two-Wheeled Robot – STM32F411

A two-wheeled self-balancing robot built around an **STM32F411CEU6** microcontroller, an **MPU6050** IMU (Kalman-filtered), wheel **encoders** for speed feedback, and **Bluetooth** remote control. The firmware is written in C (STM32 HAL) and developed with **STM32CubeIDE**.

Video Demo: https://youtube.com/shorts/qsvtq7Uw2C8?si=vpXpmR4dJR6Ff1vx

## Table of Contents
- [Features](#features)
- [Hardware](#hardware)
- [Pin Mapping](#pin-mapping)
- [Control Algorithm](#control-algorithm)
- [Project Structure](#project-structure)
- [Build and Flash](#build-and-flash)
- [Usage](#usage)
- [Tunable Parameters](#tunable-parameters)
- [Demo Videos](#demo-videos)

## Features

- Balance control loop running at **200 Hz** (driven by a TIM2 interrupt).
- Tilt estimation with an **MPU6050 + Kalman filter** (I2C at 400 kHz), with automatic **calibration** (800 samples) at every startup.
- **Cascaded control**: an outer speed PI loop (from encoders) adjusts the target tilt angle, and an inner angle PID loop (derivative term taken directly from the gyro) balances the robot.
- **Yaw hold** using a PID on the Z-axis gyro, so the robot does not drift in heading when driving straight.
- Remote control from a Bluetooth app (*BT Car Controller* style): forward, backward, left, right and diagonal moves.
- **UART telemetry** (angle, gyro, wheel speeds, yaw) for monitoring and PID tuning.
- Multiple **safety mechanisms**: the robot only runs after being ARMed, and motors are cut when it tilts beyond 25°, on an I2C error, or when the control loop timing is violated.

## Hardware

| Component | Details |
|---|---|
| Microcontroller | STM32F411CEU6 (25 MHz HSE, PLL → 96 MHz) |
| IMU | MPU6050 (I2C address `0xD0`) |
| Motors | 2 DC motors with quadrature encoders (330 pulses/rev, 4x decoding) |
| Motor driver | Driver with two PWM inputs per motor (RPWM / LPWM), 20 kHz PWM |
| Wheels | 65 mm diameter |
| Bluetooth | UART module, 9600 baud (e.g. HC-05 / HC-06) |
| Power | *(specify battery type / voltage)* |

> Please add the exact motor, driver and battery models, plus a photo of the robot, to the table above.

## Pin Mapping

| Function | Peripheral | Pins |
|---|---|---|
| MPU6050 SCL / SDA | I2C1 | PB8 / PB9 |
| Left encoder (A / B) | TIM4 | PB6 / PB7 |
| Right encoder (A / B) | TIM3 | PB4 / PB5 |
| Right motor PWM (RPWM / LPWM) | TIM1 CH1 / CH2 | PA8 / PA9 |
| Left motor PWM (RPWM / LPWM) | TIM1 CH4 / CH3 | PA11 / PA10 |
| Bluetooth TX / RX | USART2 | PA2 / PA3 |

The rotation direction of each motor can be flipped with `MOTOR_L_INVERT` / `MOTOR_R_INVERT` in `Core/Src/motor.c`.

## Control Algorithm

```
                 ┌──────────────┐  angle     ┌────────────────┐
 speed target ─▶ │ Speed PI     │  offset    │ Tilt-angle PID │ ──▶ PWM to both motors
 (Bluetooth)     │ (encoders)   │ ─────────▶ │ (D term = gyro)│        ▲
                 └──────────────┘  + 1.4°    └────────────────┘        │
                        ▲                          ▲             ± yaw-hold PID
                    encoders                MPU6050 + Kalman      (gyro Z) / steering
```

- **Inner loop (angle):** `Kp = 12.5`, `Ki = 0.06`, `Kd = 0.163`, angle setpoint `1.4°`, output limited to 95 %.
- **Outer loop (speed):** `Kp = 52`, `Ki = 2.5`, low-pass filter `α = 0.10`, angle offset limited to ±25.2°.
- **Yaw hold:** `Kp = 2.0`, `Ki = 0.4`, `Kd = 0.1` (see `Core/Inc/motion.h`).
- A timer interrupt only raises a flag; the heavy work (I2C read, encoders, PID) runs in the main loop so that interrupts are never blocked.

## Project Structure

```
.
├── Core/
│   ├── Inc/ , Src/
│   │   ├── main.c        # initialization, 200 Hz control loop, UART commands
│   │   ├── mpu.c         # MPU6050 driver + Kalman filter + calibration
│   │   ├── pid.c         # tilt-angle PID controller
│   │   ├── motor.c       # PWM output, direction inversion, limits
│   │   ├── encoder.c     # encoder reading and velocity computation
│   │   ├── motion.c      # yaw hold and turn limiting
│   │   └── bluetooth.c   # Bluetooth command decoding
│   └── Startup/          # startup code
├── Drivers/              # STM32 HAL + CMSIS
├── Balance_car.ioc       # STM32CubeMX configuration
├── STM32F411CEUX_FLASH.ld
└── README.md
```

## Build and Flash

1. Install **STM32CubeIDE**.
2. Clone the repository:
   ```bash
   git clone https://github.com/<username>/<repo-name>.git
   ```
3. In STM32CubeIDE: **File → Import → General → Existing Projects into Workspace** and select the cloned folder.
4. Click **Build**, connect an **ST-Link** programmer, then click **Run/Debug** to flash the board.

## Usage

1. Place the robot **upright and perfectly still**, then power it on. It calibrates the MPU6050 (takes a few seconds).
2. Pair your phone over Bluetooth and open a serial-terminal or controller app (like BT Car Controller) (baud rate **9600**).
3. Send commands:

| Command | Action |
|---|---|
| `Y` | **ARM** – enable balancing (only accepted when tilt is below 45°) |
| `X` or `0` | **STOP** – immediately cut the motors |
| `?` | Print help (while not armed) |
| `B` / `F` | Forward / backward *(as currently mapped in `bluetooth.h`)* |
| `L` / `R` | Turn left / right |
| `G` / `H` / `I` / `J` | Diagonal moves (forward-left, forward-right, backward-left, backward-right) |
| `S` | Stop moving (keeps balancing) |

Maximum speed over Bluetooth is **0.295 m/s** and maximum turn is **15 %** (configurable in `Core/Inc/bluetooth.h`).

**Telemetry** (sent every 800 ms while disarmed):
```
ANG=<angle*100> GY=<gyro Y*100> GZ=<gyro Z*100> VL=<left speed mm/s> VR=<right speed mm/s> SC=<angle offset*100> YAW=<yaw*10>
```

**Safety:** the robot automatically DISARMs and cuts the motors when it tilts beyond **25°**, loses communication with the MPU6050 (I2C error), or the control loop timing is violated.


## Tunable Parameters

| Parameter | File | Meaning |
|---|---|---|
| `ANGLE_SETPOINT_DEG` | `main.c` | Mechanical balance angle of the robot |
| `ANGLE_KP/KI/KD` | `main.c` | Tilt-angle PID gains |
| `SPEED_KP/KI` | `main.c` | Speed PI gains |
| `CONTROL_SIGN` | `main.c` | Set to `-1.0f` if the robot reacts in the wrong direction |
| `MOTOR_L_INVERT / MOTOR_R_INVERT` | `motor.c` | Invert each motor's direction |
| `MOTION_YAW_*` | `motion.h` | Yaw-hold PID |
| `BT_MAX_SPEED_MPS`, `BT_MAX_TURN_PCT` | `bluetooth.h` | Maximum speed and turn rate |

PID tuning tip: raise `Kp` until the robot starts to oscillate, add `Kd` to damp the oscillation, and only then add a small `Ki`.

## Demo Videos

Videos are not stored in this repository (large files bloat it). Watch them here:

| Content | Link |
|---|---|
| Self-balancing demo | *(coming soon)* |
| Bluetooth control | *(coming soon)* |
| Build process / PID tuning | *(coming soon)* |
