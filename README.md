\# Motor Fault Detection Rig — TinyML on STM32



Real-time vibration logging and on-device anomaly/fault inference running on an \*\*STM32 Nucleo-F401RE\*\* microcontroller with an \*\*RS-385 DC motor (fan load)\*\* and \*\*MPU6050/MPU6500 IMU\*\*.



!\[Hardware Rig](assets/rig.jpg) <!-- Replace with a photo of your benchtop rig -->



\---



\## Hardware \& Benchmark Summary



| Component / Metric | Specification |

| :--- | :--- |

| \*\*Microcontroller\*\* | STM32 Nucleo-F401RE (ARM Cortex-M4 @ 84 MHz, 512 KB Flash, 96 KB RAM) |

| \*\*Vibration Sensor\*\* | MPU6050 / MPU6500 (3-axis accelerometer + gyroscope over I2C) |

| \*\*Test Plant\*\* | RS-385 DC motor with fan load |

| \*\*RTOS \& Acquisition\*\* | FreeRTOS deterministic \*\*1 kHz\*\* (1 ms period) vibration logger |

| \*\*Edge ML Runtime\*\* | \*\*X-CUBE-AI\*\* (STM32CubeIDE) |

| \*\*Model\*\* | \*\*INT8-quantized TinyCNN\*\* |

| \*\*Measured Inference Latency\*\* | \*\*35.6 ms\*\* per inference (verified on-board) |



\---



\## System Pipeline



```text

\[RS-385 Motor + Fan Load]

&#x20;         │

&#x20;         ▼

\[MPU6050 / MPU6500 IMU] ──(I2C Fast Mode)──▶ \[STM32F401RE: FreeRTOS 1 kHz Logger]

&#x20;                                                       │

&#x20;                                                       ▼

&#x20;                                           \[Windowed Vibration Buffer]

&#x20;                                                       │

&#x20;                                                       ▼

&#x20;                                      \[X-CUBE-AI: INT8 TinyCNN (35.6 ms)]

&#x20;                                                       │

&#x20;                                                       ▼

&#x20;                                           \[Fault / Normal Telemetry (UART)]



