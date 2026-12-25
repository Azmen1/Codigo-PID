# Codigo-PID — DC Motor Speed PID Controller (Arduino)

[![CI](https://github.com/Azmen1/Codigo-PID/actions/workflows/ci.yml/badge.svg)](https://github.com/Azmen1/Codigo-PID/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/Azmen1/Codigo-PID)](https://github.com/Azmen1/Codigo-PID/releases)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
![Platform](https://img.shields.io/badge/Platform-Arduino%20Uno%20(AVR)-00979D?logo=arduino&logoColor=white)

Closed-loop PID controller for DC motor angular velocity (`rad/s`) using **hybrid M/T encoder measurement**, designed for Arduino boards (e.g., Arduino Uno).

## Pinout

| Constant | Pin | Function |
| --- | --- | --- |
| `ENCODER_PIN` | `2` | Encoder signal input (external interrupt) |
| `EEP` | `3` | Driver enable / PWM |
| `IN1` | `4` | Direction 1 (no PWM on Arduino Uno) |
| `IN2` | `5` | Direction 2 |

> **Hardware note:** if using a **DRV8833** driver, tie `nSLEEP` `HIGH` and drive PWM on `IN1`/`IN2` using Arduino Uno PWM-capable pins (`3, 5, 6, 9, 10, 11`).

<p align="center">
  <img src="docs/wiring.svg" alt="Codigo-PID Arduino Uno wiring diagram" width="760" />
</p>

## Implemented Features

- **Sampling period (`Ts`):** `100 ms` (`INTERVALO_PID_MS`)
- **Hybrid M/T measurement:** computes velocity from the exact microsecond interval between pulses, reducing fixed-window quantization error.
- **Interrupt debounce:** `1500 µs` (`DEBOUNCE_PULSO_US`) to reject glitches/EMI/bounce (supports up to ~`349 rad/s` / ~`3330 RPM` with `12` pulses/rev).
- **Stop timeout:** `1.5 s` (`TIMEOUT_PARADO_US`) without pulses resets estimated velocity to zero (with a physical upper-bound decay while waiting for the next pulse).
- **Derivative on measurement:** prevents *derivative kick* on setpoint step changes, smoothed with a low-pass filter (`DERIV_FILTER_ALPHA = 0.25`).
- **Conditional anti-windup:** freezes integration when the output is saturated (`0` or `255`) and caps integration `dt` (`0.5 s`).
- **Non-blocking Serial setpoint:** fixed-size C buffer (no dynamic `String` allocation) for live target updates.

## Tuning Parameters

Current gains (tuned for `Ts = 100 ms` with hybrid M/T measurement):

```cpp
float kp = 5.0f;
float ki = 10.0f;
float kd = 0.25f;
```

Previous tuning reference recorded in the sketch (`Ts = 3000 ms`, `Ku = 9.05`, `Pu = 6.0`):

| Method | Kp | Ki | Kd |
| --- | --- | --- | --- |
| Ziegler–Nichols P | `4.525` | — | — |
| Ziegler–Nichols PI | `4.0725` | `0.8145` | — |
| Ziegler–Nichols PID | `5.43` | `1.086` | `4.0725` |
| Tyreus–Luyben PI | `2.828125` | `0.21425189` | — |
| Tyreus–Luyben PID | `4.11363636` | `0.31163912` | `3.91774892` |

## Usage

1. Open `pid_motor/pid_motor.ino` in the **Arduino IDE** (follows the matching folder/sketch naming convention).
2. Adjust `PULSOS_POR_VOLTA` (default `12.0f`) and `kp`, `ki`, `kd` to match your motor + encoder setup.
3. Upload to the board and open the **Serial Plotter** or **Serial Monitor** at **`9600 baud`**.
4. Telemetry is streamed every `200 ms` in the format:
   ```text
   Setpoint:20.00,Medido:19.85,PWM:142
   ```
5. To update the setpoint live, send a number followed by a newline (e.g., `15`, or `0` to stop the motor). Values are clamped between `0` and `300 rad/s`.

## License

Distributed under the **MIT License** — see [LICENSE](LICENSE).
