# Motor Fault Detection Rig — TinyML on STM32

End-to-end benchtop predictive maintenance system running deterministic **1 kHz vibration acquisition** and **INT8 TinyCNN inference** on an **STM32 Nucleo-F401RE** microcontroller, with live fault alerting via LCD and buzzer.

---

## System Architecture & Specs

| Layer | Specification |
| :--- | :--- |
| **Microcontroller** | STM32 Nucleo-F401RE (ARM Cortex-M4 @ 84 MHz, 512 KB Flash, 96 KB RAM) |
| **Vibration Sensor** | MPU6050 / MPU6500 (3-axis accelerometer + gyroscope over I2C) |
| **Plant & Drive** | RS-385 DC motor (fan load), L298N driver (common ground + decoupling caps), PWM speed control & ADC/RPM sensing |
| **Firmware & RTOS** | STM32CubeIDE + FreeRTOS (**1 kHz** / 1 ms deterministic vibration logger) |
| **Edge ML Runtime** | **X-CUBE-AI** (INT8-quantized TinyCNN, **< 20 KB** model RAM target) |
| **Measured Inference Baseline** | **35.6 ms** per inference (verified on-board) |
| **On-Board Alerts & Co-Execution** | LCD status + buzzer fault alert, targeting co-execution alongside EKF state estimation |

---

## Signal & Inference Pipeline

```text
[RS-385 Motor + Fan Load (L298N PWM: 30/40/50/60%)]
                        │
                        ▼
[MPU6050 / MPU6500 IMU] ──(I2C)──▶ [STM32F401RE: FreeRTOS 1 kHz Logger]
                                              │
                                              ▼
                                 [Live Windowing & Preprocessing]
                                              │
                                              ▼
                       [X-CUBE-AI: INT8 TinyCNN (35.6 ms, <20 KB RAM)]
                                              │
                                              ▼
                           [LCD + Buzzer Fault Alert / UART Telemetry]
