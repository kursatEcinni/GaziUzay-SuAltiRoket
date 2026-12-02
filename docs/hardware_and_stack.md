# SARA Hardware, Software Stack & Testbench Context

**Purpose:** Companion file to `sara_spec_for_code_review.md` describing the current vehicle architecture, hardware interfaces, and bench-test setup for an AI code/PID sanity check.  
**Development Stage:** Early prototype — mechanical details, depth sensor, and rocket release/ignition hardware are still `TBD`. Current focus is **PID control architecture and bench testing**.

## 1. Compute & Firmware Stack

- **MCU:** `ESP32-S3`
- **Framework:** Arduino (`C++`)
- **Scheduling:** Cooperative multitasking via the `TaskScheduler` library (no RTOS preemptive tasks currently used).
- **Target PID / Control Loop Frequency:** `TBD` (open to reviewer recommendations for underwater servo + BNO055 + `TaskScheduler` timing).

## 2. Propulsion & Control Surfaces

| Subsystem | Configuration | Driver / Interface | Notes |
| :--- | :--- | :--- | :--- |
| **Thrusters** | 2× counter-rotating tail thrusters (net-zero torque) | Unidirectional (single-way) ESCs | **No reverse thrust.** Stage 1 turn-around must use forward thrust + yaw steering. |
| **Tail Fins** | 4× independent fins in `+` configuration | 4× separate PWM servos | Currently 4 separate channels (could be simplified to 2 paired channels later if roll control isn't needed). |
| **Nose Release & Rocket Ignition** | `TBD` | `TBD` | Not yet implemented on hardware. |

## 3. Sensors & State Estimation

| Measurement | Hardware | Mounting / Notes |
| :--- | :--- | :--- |
| **Attitude & Acceleration** | `BNO055` IMU (planned) | Standard aircraft body-frame orientation: yaw/heading axis aligned with forward surge direction. |
| **Depth (Production)** | `TBD` | Final underwater pressure/depth sensor not yet selected. |
| **Depth (Current Bench Test)** | **Potentiometer** (analog input) | Used to inject simulated depth readings while testing PID + real servos + `BNO055` on the bench. |
| **Velocity & Distance** | Power/current module + `BNO055` | Motor current → estimated RPM → estimated speed, fused with IMU acceleration for dead-reckoning (`10 m`, `30 m`, `50 m` legs). |

## 4. Power & Safety Wiring

- **Main Power & Emergency Stop Buttons:** Handled **purely electrically/in hardware** (physical power cut-off; not monitored by ESP32-S3 GPIOs).
- **Start / Trigger Button:** Connected to an **ESP32-S3 GPIO** input.

## 5. Review Focus for This Codebase

> When reviewing the single-file Arduino code against `sara_spec_for_code_review.md`, prioritize:
> 1. **PID sanity check:** Loop `dt` stability under `TaskScheduler`, anti-windup, derivative kick, output clamping, and `+`-fin servo mixing (pitch, yaw, and whether roll is handled).
> 2. **Bench-test safety:** Ensuring the potentiometer fake-depth test mode is cleanly isolated and won't cause issues when swapping in a real depth sensor.
> 3. **Hardware-software alignment:** Verifying unidirectional ESC assumptions, `BNO055` angle wrap-around (`0°/360°` yaw handling), and `>+30°` pitch detection for Stage 2.
