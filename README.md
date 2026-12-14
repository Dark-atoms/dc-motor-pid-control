# DC Motor Speed Measurement and PID Control (Arduino)

[![Arduino Uno](https://img.shields.io/badge/board-Arduino%20Uno-00979D?logo=arduino&logoColor=white)](https://docs.arduino.cc/hardware/uno-rev3/)
[![MCU](https://img.shields.io/badge/MCU-ATmega328P%20%4016%20MHz-informational)](https://www.microchip.com/en-us/product/atmega328p)
[![Language](https://img.shields.io/badge/language-C%2B%2B%20(Arduino)-blue?logo=cplusplus)](https://docs.arduino.cc/language-reference/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

Three Arduino Uno sketches that build up a small closed-loop DC motor drive, one
step at a time: measuring speed with a Hall sensor, driving the motor through an
H-bridge, and closing the loop with a PID controller that can be tuned live over
the serial port.

## Contents

- [Features](#features)
- [Project structure](#project-structure)
- [Hardware](#hardware)
- [Circuit](#circuit)
- [How it works](#how-it-works)
- [Getting started](#getting-started)
- [PID tuning tips](#pid-tuning-tips)
- [Troubleshooting](#troubleshooting)
- [Author](#author) · [License](#license)

## Features

- **Interrupt-based RPM measurement** on INT0 with 1 ms debounce, exponential
  low-pass filtering and automatic stop detection.
- **2 kHz complementary H-bridge PWM** generated directly on Timer1 (Fast PWM,
  `ICR1 = 1000`), with a 5 µs dead time to prevent shoot-through.
- **Closed-loop PID speed control** at a fixed 100 ms update rate, with integral
  clamping (anti-windup) and output saturation to 0–255.
- **Live tuning over serial**: change the setpoint and `Kp`, `Ki`, `Kd` without
  re-flashing.
- **Telemetry** every 400 ms (setpoint, RPM, error, output, gains).
- No external libraries: plain Arduino core plus direct register access.

## Project structure

| Step | Sketch | What it does |
|------|--------|--------------|
| 1 | [`01_rpm_measurement`](01_rpm_measurement) | Measures RPM from a Hall sensor using an interrupt, debounce and a low-pass filter |
| 2 | [`02_hbridge_pwm`](02_hbridge_pwm) | 2 kHz complementary PWM for a full H-bridge using Timer1, with dead time and forward/stop/reverse control |
| 3 | [`03_pid_speed_control`](03_pid_speed_control) | Closed-loop speed control: Hall-sensor feedback + PID with anti-windup, live tuning over serial |

## Hardware

| Part | Notes |
|------|-------|
| Arduino Uno | ATmega328P, 16 MHz |
| Brushed DC motor | Small 5–12 V motor with a magnet on the shaft or a disc |
| Hall-effect sensor | e.g. MH-series module, open-collector output, active LOW |
| Motor driver | H-bridge module (L298N, BTS7960, …) or a discrete MOSFET bridge |
| Motor supply | Separate supply sized for the motor's stall current |

### Pin connections

| Signal | Arduino pin | Used in |
|--------|-------------|---------|
| Hall sensor output | D2 (INT0) | 01, 03 |
| PWM to motor driver | D9 | 03 |
| Direction (optional) | D8 | 03 |
| H-bridge side A | D10 | 02 |
| H-bridge side B | D6 | 02 |

## Circuit

### System block diagram

```mermaid
flowchart LR
    SP[Setpoint<br/>via Serial] --> SUM((Σ))
    SUM -- error --> PID[PID controller<br/>Arduino Uno]
    PID -- PWM D9 --> DRV[H-bridge /<br/>motor driver]
    DRV --> M[DC motor]
    M -- magnet --> HALL[Hall sensor]
    HALL -- pulses D2 / INT0 --> RPM[RPM estimate<br/>+ low-pass filter]
    RPM -- measured RPM --> SUM
```

### Wiring (sketch 03)

```
                 +5V ─────────┬──────────────┐
                              │              │
                       ┌──────┴─────┐  ┌─────┴──────┐
   magnet on shaft     │ Hall       │  │ Arduino    │       ┌─────────────┐    Vmotor +
        ───► (N)       │ sensor     │  │ Uno        │       │             │◄───────
                       │        OUT ├─►│ D2 (INT0)  │       │  H-bridge   │
                       └──────┬─────┘  │ D9  (PWM)  ├──────►│ EN / IN     ├──► M+ ┐
                              │        │ D8  (DIR)  ├──────►│ DIR         │      (M)
                              │        │ GND        │       │             ├──► M- ┘
                              │        └─────┬──────┘       └──────┬──────┘
                 GND ─────────┴──────────────┴─────────────────────┴───────── Vmotor −
                                       (common ground)
```

- The Hall sensor output is open-collector; the sketch enables the internal
  pull-up on D2, so no external resistor is needed for short wires.
- Power the motor from its own supply through the driver. **Do not power the
  motor from the Arduino's 5 V pin.**
- Tie all grounds (Arduino, sensor, driver, motor supply) together.
- Sketch 02 drives the two bridge halves from D10 (side A) and D6 (side B)
  instead. With a discrete MOSFET bridge, use proper gate drivers and flyback
  diodes.

## How it works

### 1. RPM measurement
The Hall sensor pulls the line LOW each time the magnet passes, so the sketch
triggers on the FALLING edge. The interrupt stores the time between pulses;
pulses closer than 1 ms are ignored as bounce. RPM is

```
RPM = (1e6 / interval_us) / pulses_per_rev × 60
```

and is smoothed with an exponential filter
(`rpm_f = α·rpm + (1 − α)·rpm_f`; α = 0.2 in sketch 01, 0.12 in sketch 03).
If no pulse arrives within the timeout (0.8 s in 01, 1 s in 03) the motor is
reported as stopped.

### 2. H-bridge PWM
Timer1 runs in Fast PWM mode with `ICR1 = 1000` and a prescaler of 8, giving
16 MHz / (8 × 1000) = 2 kHz. The compare and overflow interrupts switch the two
bridge sides with a 5 µs dead time so that both sides are never on together.
Send a number 0–10 over serial: below 5 is reverse, 5 is stop, above 5 is forward.

### 3. PID speed control
Every 100 ms the filtered RPM is compared with the setpoint and the controller
computes

```
u = Kp·e + Ki·∫e dt + Kd·de/dt
```

The integral is clamped to ±255 (anti-windup) and the output is saturated to
the PWM range 0–255 before it is written to D9. Defaults: setpoint 280 RPM,
`Kp = 0.8`, `Ki = 0.6`, `Kd = 0.2`.

Serial commands (9600 baud, newline-terminated):

| Command | Effect |
|---------|--------|
| `S:300` | Set target speed to 300 RPM |
| `Kp:0.8` | Set proportional gain |
| `Ki:0.6` | Set integral gain |
| `Kd:0.2` | Set derivative gain |
| `RESET` | Clear the integral and derivative state |

## Getting started

### Arduino IDE

1. Clone the repository:
   ```bash
   git clone https://github.com/Dark-atoms/dc-motor-pid-control.git
   ```
2. Open one sketch folder in the Arduino IDE (each folder contains one `.ino`).
3. Select **Arduino Uno** and the right port, then upload.
4. Open the Serial Monitor at **9600 baud** with line ending set to *Newline*.

### arduino-cli

```bash
arduino-cli core install arduino:avr
arduino-cli compile --fqbn arduino:avr:uno 03_pid_speed_control
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 03_pid_speed_control
arduino-cli monitor -p /dev/ttyACM0 -c baudrate=9600
```

Set `pulsesPerRevolution` to the number of magnets on the shaft before uploading.

## PID tuning tips

1. Start with `Ki:0` and `Kd:0`. Raise `Kp` until the speed responds quickly
   but begins to oscillate, then back it off by about half.
2. Add `Ki` slowly until the steady-state error disappears.
3. Add a little `Kd` only if there is overshoot; the RPM signal is noisy, so a
   large `Kd` makes the output jittery.
4. Send `RESET` after big gain changes to clear the integral term.

## Troubleshooting

| Symptom | Check |
|---------|-------|
| RPM always 0 | Sensor wiring to D2, magnet polarity and distance, sensor LED blinks when the magnet passes |
| RPM reads double or half | `pulsesPerRevolution` does not match the number of magnets |
| Motor runs at full speed and never settles | Setpoint above the motor's maximum RPM, or feedback not reaching D2 |
| Arduino resets when the motor starts | Motor sharing the Arduino supply; use a separate supply with a common ground |
| Bridge gets hot in sketch 02 | Increase `DEAD_TIME_US` or check the gate drive of the bridge |

## Author

**Subhrojyoti Mandal**, Department of EEE, Khulna University of Engineering &
Technology (KUET).
GitHub: [@Dark-atoms](https://github.com/Dark-atoms)

## License

Released under the MIT License, see [LICENSE](LICENSE).
