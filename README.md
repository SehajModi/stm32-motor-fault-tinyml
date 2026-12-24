# Motor Fault Detection Rig — Embedded Systems & TinyML on STM32

End-to-end benchtop predictive maintenance system combining deterministic **1 kHz FreeRTOS vibration acquisition** with **on-device INT8 TinyCNN inference** on an **STM32 Nucleo-F401RE** microcontroller, designed to detect mechanical motor faults in real time and trigger local LCD and buzzer alerts.

---

## System Overview & Verified Benchmarks

| Layer | Specification |
| :--- | :--- |
| **Microcontroller** | STM32 Nucleo-F401RE (ARM Cortex-M4 @ 84 MHz, 512 KB Flash, 96 KB RAM) |
| **Vibration Sensor** | MPU6050 / MPU6500 (3-axis accelerometer + gyroscope over I2C) |
| **Plant & Drive** | RS-385 DC motor (fan load), L298N driver (common ground + decoupling caps), PWM speed control & ADC/RPM sensing |
| **RTOS & Acquisition** | STM32CubeIDE + FreeRTOS (**1 kHz** / 1 ms deterministic vibration logger) |
| **Edge ML Runtime** | **X-CUBE-AI** (INT8-quantized TinyCNN, **< 20 KB** model RAM target) |
| **Measured Inference Latency** | **35.6 ms** per inference (verified on-board) |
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
```

---

## Embedded Systems & Firmware Highlights

* **Deterministic 1 kHz Acquisition:** FreeRTOS-based vibration logger running on the STM32F401RE (Cortex-M4 @ 84 MHz), reading 3-axis accelerometer/gyroscope data from the MPU6050/MPU6500 over I2C and streaming to a host logger with verified accel filter configuration.
* **Hardware Rig & Drive Electronics:** RS-385 DC motor with fan load driven through an L298N H-bridge with common grounding, decoupling capacitors, PWM duty-cycle control (30/40/50/60%), and ADC/RPM sensing.
* **Concurrency & Real-Time Execution:** Designed to run live windowing, preprocessing, and 35.6 ms X-CUBE-AI inference concurrently with 1 kHz sampling (via ping-pong double buffering and FreeRTOS task synchronization) alongside an Extended Kalman Filter (EKF) without dropping ticks.
* **Standalone Edge Feedback:** Local fault indication via LCD readout and buzzer alarm so the rig operates independently without a host PC.

---

## Deep Learning & Edge ML (TinyML) Highlights

* **Model & Quantization:** Lightweight **TinyCNN** quantized to **INT8** and deployed to the Cortex-M4 via **STM32 X-CUBE-AI**, meeting a strict **< 20 KB model RAM** budget with a **35.6 ms** measured on-board inference baseline (~28 inferences/sec) and golden-check numerical verification between host and MCU.
* **Anti-Leakage Data Collection Protocol:**
  * **Fault Modes:** Normal operation, fan-blade imbalance, loose mounting, blocked airflow, and `normal_ramp` sweeps.
  * **Operating Points:** Recorded across four PWM duties (**30%, 40%, 50%, 60%**), verifying spectral fault signatures across at least two duties per fault condition.
  * **Session Rigor:** **60-second** runs with the **first 3 seconds dropped** (startup transient removal), **≥ 5 repeats across different days** in randomized order, and complete per-file metadata.
* **Evaluation & Ablations:** Benchmarked on **held-out sessions and operating conditions** (no random window leakage), comparing a classical **FFT baseline** against the **INT8 TinyCNN** with systematic ablations before final quantization and export.

---

## Project Roadmap & Status

- [x] **Phase 1 — Logger & On-Board Baseline:** 1 kHz FreeRTOS vibration logger running cleanly; INT8 TinyCNN imported into X-CUBE-AI with **35.6 ms** measured on-board latency (< 20 KB model RAM budget).
- [ ] **Phase 2 — Motor Rig Integration:** Shaft/clamp mounting, L298N wiring with common ground and decoupling caps, PWM/ADC/RPM bring-up, and pilot spectral checks.
- [ ] **Phase 3 — Multi-Day Dataset Collection:** Full 60 s protocol across 30/40/50/60% duties and `normal_ramp` runs.
- [ ] **Phase 4 — Model Training & Ablations:** Train on real rig data, benchmark FFT baseline vs. TinyCNN on held-out sessions, quantize and export.
- [ ] **Phase 5 — Live On-Board Deployment:** Concurrent 1 kHz sampling + inference (ping-pong double buffering) alongside EKF, driving LCD and buzzer alerts.
- [ ] **Phase 6 — Final Release:** Final benchmark table, documented limitations, and 2-minute hardware demo video.

---

## Team & Ownership

* **Sehaj Modi:** Hardware rig, STM32/FreeRTOS firmware, 1 kHz sensor acquisition, recordings, and on-board X-CUBE-AI integration.
* **Harshit:** Deep learning architecture, training pipeline, FFT vs. CNN benchmarking, ablations, and quantization.

---

## Build & Run

1. Open `vib_test.ioc` in **STM32CubeIDE** (with X-CUBE-AI enabled).
2. Wire the MPU6050/MPU6500 to the STM32 Nucleo-F401RE I2C pins (`SCL` / `SDA`, 3.3V, GND).
3. Flash to the Nucleo-F401RE and connect a serial monitor at `115200` baud to verify 1 kHz vibration streaming and on-board inference timing.
