# 🦅 Eagle-1 Quadcopter

<div align="center">

![Eagle-1 Banner](https://img.shields.io/badge/Eagle--1-Quadcopter-orange?style=for-the-badge&logo=data:image/svg+xml;base64,PHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCAyNCAyNCI+PHBhdGggZmlsbD0id2hpdGUiIGQ9Ik0xMiAyTDIgN2wxMCA1IDEwLTV6TTIgMTdsOCA0IDgtNHYtNWwtOCA0LTgtNHoiLz48L3N2Zz4=)

[![Build Status](https://github.com/yourusername/Eagle-1-Quadcopter/actions/workflows/firmware_build.yml/badge.svg)](https://github.com/yourusername/Eagle-1-Quadcopter/actions)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Platform](https://img.shields.io/badge/Platform-Arduino%20%7C%20STM32-blue)](https://www.arduino.cc/)
[![IMU](https://img.shields.io/badge/IMU-MPU--6050-green)](https://invensense.tdk.com/products/motion-tracking/6-axis/mpu-6050/)
[![Frame](https://img.shields.io/badge/Frame-250mm-red)](hardware/)
[![Version](https://img.shields.io/badge/Version-1.3.0-brightgreen)](CHANGELOG.md)

**A fully custom 250mm FPV racing quadcopter with bespoke PID flight controller, Mahony AHRS, and real-time telemetry.**

[Features](#-features) · [Hardware](#-hardware) · [Firmware](#-firmware) · [Build Guide](#-build-guide) · [Tuning](#-pid-tuning) · [Simulations](#-simulations) · [Flight Data](#-flight-data)

</div>

---

## 📖 Table of Contents

1. [Project Overview](#-project-overview)
2. [Features](#-features)
3. [Hardware Specifications](#-hardware-specifications)
4. [Bill of Materials](#-bill-of-materials)
5. [Wiring & Pinout](#-wiring--pinout)
6. [Firmware Architecture](#-firmware-architecture)
7. [Build Guide](#-build-guide)
8. [Calibration Procedure](#-calibration-procedure)
9. [PID Tuning](#-pid-tuning)
10. [Flight Modes](#-flight-modes)
11. [Simulations](#-simulations)
12. [Flight Data & Results](#-flight-data--results)
13. [Troubleshooting](#-troubleshooting)
14. [Contributing](#-contributing)
15. [License](#-license)

---

## 🚁 Project Overview

The **Eagle-1** is a hand-built 250mm quadcopter platform designed as a complete end-to-end aerospace engineering project. Every layer — from carbon fibre frame geometry to the real-time attitude estimation algorithm — was designed, implemented, tested, and iterated from scratch.

This is not a Betaflight clone. Eagle-1 runs a **custom C++ firmware** stack written entirely from first principles, covering:

- A **Mahony complementary filter** for sensor fusion (gyroscope + accelerometer)
- A **cascaded PID controller** with anti-windup and derivative filtering
- **SBUS receiver parsing** for FrSky D16 RC link
- **DSHOT300 ESC protocol** for low-latency motor control
- A **non-blocking telemetry engine** over UART to a ground station
- **Pre-arm safety checks** and hardware fault detection

The project was conceived as a platform for **control systems research**, particularly investigating the effects of filter bandwidth on attitude loop stability and the trade-offs between derivative-on-measurement vs. derivative-on-error in aggressive manoeuvre recovery.

> **Current Status:** Flying, tuned, and collecting data. Version 1.3.0 is the stable release. Active development on v2.0 (GPS hold + optical flow).

---

## ✨ Features

| Feature | Details |
|---|---|
| **Frame** | Custom 250mm symmetric X-frame, 3mm carbon fibre |
| **Flight Controller** | Arduino Nano / STM32F411 (Blackpill) |
| **IMU** | InvenSense MPU-6050 (6-DOF) |
| **Attitude Estimator** | Mahony AHRS at 1 kHz |
| **PID Loop Rate** | 500 Hz (Roll/Pitch), 250 Hz (Yaw) |
| **Motor Protocol** | DSHOT300 |
| **RC Protocol** | SBUS (FrSky X8R) |
| **Telemetry** | MSP v1 over UART @ 115200 baud |
| **Flight Modes** | Acro, Angle, Horizon |
| **Arming** | Stick-gesture + physical switch |
| **Safety** | Throttle-low arm lock, IMU health check, RSSI monitor |
| **Logging** | In-flight black box via SD card (CSV) |

---

## 🔧 Hardware Specifications

### Frame
| Parameter | Value |
|---|---|
| Geometry | Symmetric X |
| Motor-to-motor | 250 mm diagonal |
| Material | T700 3K carbon fibre, 3mm top/bottom plates |
| Arm thickness | 4mm tubular CF arms |
| Stack mounting | 30.5 × 30.5 mm |
| Weight (bare frame) | 148 g |

### Propulsion
| Component | Specification |
|---|---|
| Motors | EMAX RS2205 2300KV |
| Propellers | HQProp 5×4.5×3 (5" tri-blade) |
| ESCs | Racerstar REV35 35A BLHeli_32 |
| Battery | Tattu 1500mAh 4S 95C LiPo |
| Max Thrust (per motor) | ~850 g @ 100% throttle |
| Total max thrust | ~3400 g (thrust-to-weight ≈ 5.3:1) |

### Avionics Stack
| Component | Part | Notes |
|---|---|---|
| Flight Controller | STM32F411 Blackpill | 100 MHz, 128KB SRAM |
| IMU | MPU-6050 | I²C @ 400 kHz |
| Barometer | BMP280 | I²C @ 400 kHz |
| RC Receiver | FrSky X8R | SBUS output |
| FPV Camera | Runcam Swift 2 | 600TVL, 2.3mm lens |
| VTX | TBS Unify Pro32 | 25–800mW 5.8GHz |
| OSD | AT7456E | Integrated via FC |
| GPS | BN-880 | UART @ 9600 baud (v2.0) |

### Power Distribution
| Rail | Voltage | Consumers |
|---|---|---|
| Main | 14.8V (4S) | ESCs, VTX (via reg.) |
| 5V regulated | 5V | FC, Receiver, GPS |
| 3.3V regulated | 3.3V | IMU, Baro, OSD |

---

## 📦 Bill of Materials

| # | Component | Qty | Unit Price (USD) | Supplier |
|---|---|---|---|---|
| 1 | STM32F411 Blackpill | 1 | $4.50 | WeAct Studio |
| 2 | MPU-6050 breakout board | 1 | $1.20 | AliExpress |
| 3 | BMP280 breakout | 1 | $0.90 | AliExpress |
| 4 | EMAX RS2205 2300KV | 4 | $14.99 | EMAX |
| 5 | Racerstar REV35 35A ESC | 4 | $12.99 | Banggood |
| 6 | HQProp 5×4.5×3 | 2 pairs | $2.50 | GetFPV |
| 7 | FrSky X8R Receiver | 1 | $25.99 | FrSky |
| 8 | Tattu 1500mAh 4S 95C | 1 | $28.99 | Tattu |
| 9 | Runcam Swift 2 | 1 | $29.99 | Runcam |
| 10 | TBS Unify Pro32 5G8 | 1 | $32.99 | TBS |
| 11 | 250mm CF Frame (custom) | 1 | ~$18.00 | Taobao |
| 12 | 30.5mm M3 standoffs (×8) | 1 set | $2.00 | Amazon |
| 13 | XT60 connectors | 2 | $1.00 | Amazon |
| 14 | 18AWG silicone wire | 1m | $2.50 | Amazon |
| 15 | Capacitor 1000µF 25V | 2 | $0.50 | Amazon |
| 16 | Vibration damping grommets | 8 | $1.00 | Amazon |
| **TOTAL** | | | **~$212** | |

> **Note:** Frame cost assumes self-manufacturing from raw CF sheet. Pre-built equivalent frames (e.g., Armattan Chameleon) cost ~$45 and are a direct drop-in.

---

## 🔌 Wiring & Pinout

### STM32F411 Blackpill Pinout

```
                     ┌──────────────────────────────────────┐
                     │         STM32F411 Blackpill           │
                     │                                        │
  MPU-6050 SCL ──────┤ PB6  (I2C1_SCL)    (I2C1_SDA)  PB7 ├──── MPU-6050 SDA
  BMP280  SCL ───────┤ PB10 (I2C2_SCL)    (I2C2_SDA) PB11 ├──── BMP280  SDA
  FrSky SBUS  ───────┤ PA10 (USART1_RX)  (USART1_TX) PA9  ├──── Telemetry TX
  SD Card CS  ───────┤ PA4  (SPI1_NSS)    (SPI1_SCK)  PA5  ├──── SD Card SCK
  SD Card MOSI───────┤ PA7  (SPI1_MOSI)   (SPI1_MISO) PA6  ├──── SD Card MISO
                     │                                        │
  Motor 1 (FL)───────┤ PB0  (TIM3_CH3)    (TIM3_CH4) PB1  ├──── Motor 2 (FR)
  Motor 3 (RL)───────┤ PA0  (TIM5_CH1)    (TIM5_CH2) PA1  ├──── Motor 4 (RR)
                     │                                        │
  Arm Switch  ───────┤ PC13 (GPIO_IN)     (USART2_TX) PA2  ├──── OSD UART
  LED (Status)───────┤ PC14 (GPIO_OUT)                       │
  Battery ADC ───────┤ PA3  (ADC1_IN3)                       │
                     │                                        │
  VCC 3.3V    ───────┤ 3V3                          GND     ├──── GND
                     └──────────────────────────────────────┘
```

### Motor Layout & Rotation Direction

```
         FRONT
    
    1 (CCW) ─── 2 (CW)
       │    ╲╱    │
       │    ╱╲    │
    3 (CW)  ─── 4 (CCW)

         REAR

  Motor 1: Front-Left  → Counter-clockwise
  Motor 2: Front-Right → Clockwise
  Motor 3: Rear-Left   → Clockwise
  Motor 4: Rear-Right  → Counter-clockwise
```

### ESC Signal Wiring (DSHOT300)

Each ESC receives a single digital signal line from the FC. No separate ground needed for DSHOT (signal-referenced to common GND via power leads).

| Motor | FC Pin | ESC Signal Wire |
|---|---|---|
| Motor 1 (FL) | PB0 | ESC1 Signal (white) |
| Motor 2 (FR) | PB1 | ESC2 Signal (white) |
| Motor 3 (RL) | PA0 | ESC3 Signal (white) |
| Motor 4 (RR) | PA1 | ESC4 Signal (white) |

### I²C Bus

Both MPU-6050 and BMP280 can share a single I²C bus. The MPU-6050 AD0 pin is tied LOW for address `0x68`; BMP280 SDO pulled LOW for address `0x76`.

---

## 🧠 Firmware Architecture

```
firmware/
├── main.ino            ← Arduino entry point; task scheduler (1kHz timer)
├── config.h            ← All compile-time constants & pin definitions
├── pid_controller.h    ← PID class declaration
├── pid_controller.cpp  ← Cascaded PID with anti-windup, D-filter
├── imu_filter.h        ← Mahony AHRS declaration
├── imu_filter.cpp      ← Mahony AHRS implementation (1 kHz)
├── motors.h            ← DSHOT300 generation
├── motors.cpp          ← DSHOT bit-banging & arming sequence
├── receiver.h          ← SBUS decoder
├── receiver.cpp        ← SBUS 25-byte frame parser
├── telemetry.h         ← MSP v1 protocol
├── telemetry.cpp       ← Non-blocking MSP packet builder/sender
├── blackbox.h          ← SD card logging
└── blackbox.cpp        ← CSV log at 200 Hz
```

### Control Loop Diagram

```
RC Input (SBUS)
      │
      ▼
 ┌─────────────┐     ┌──────────────────┐
 │ Setpoint    │     │  MPU-6050        │
 │ Parser      │     │  (Gyro + Accel)  │
 │ (roll/pitch │     │  @ 1 kHz via I2C │
 │  yaw/throt) │     └────────┬─────────┘
 └─────┬───────┘              │
       │                      ▼
       │              ┌───────────────┐
       │              │ Mahony AHRS   │
       │              │ Quaternion    │
       │              │ → Euler Angles│
       │              └───────┬───────┘
       │                      │
       │         Roll, Pitch, Yaw (angles)
       │         Roll, Pitch, Yaw (rates)
       │                      │
       ▼                      ▼
 ┌─────────────────────────────────────┐
 │          Cascaded PID               │
 │                                     │
 │  Outer Loop (Angle mode only):      │
 │    error = setpoint_angle - angle   │
 │    → rate_setpoint                  │
 │                                     │
 │  Inner Loop (Rate):                 │
 │    error = rate_setpoint - gyro     │
 │    → motor_mix_delta                │
 └─────────────┬───────────────────────┘
               │
               ▼
        ┌─────────────┐
        │ Motor Mixer │
        │ (X-frame)   │
        └──────┬──────┘
               │
    ┌──────────┼──────────┐
    ▼          ▼          ▼          ▼
  ESC1       ESC2       ESC3       ESC4
(DSHOT300) (DSHOT300) (DSHOT300) (DSHOT300)
```

### Timing Budget (1 ms tick @ 1 kHz)

| Task | Frequency | Duration | Priority |
|---|---|---|---|
| IMU read (I²C DMA) | 1000 Hz | ~150 µs | CRITICAL |
| Mahony AHRS update | 1000 Hz | ~30 µs | CRITICAL |
| PID inner loop | 500 Hz | ~20 µs | HIGH |
| Motor output (DSHOT) | 500 Hz | ~50 µs | HIGH |
| RC input (SBUS parse) | 112 Hz | ~10 µs | MEDIUM |
| Blackbox log | 200 Hz | ~800 µs | LOW |
| Telemetry TX | 50 Hz | ~200 µs | LOW |
| Battery ADC | 10 Hz | ~5 µs | LOW |

---

## 🔨 Build Guide

### Prerequisites — Software

```bash
# Arduino IDE with STM32duino board support
# Board: Generic STM32F4 Series → STM32F411CEUx (Blackpill)

# Required libraries (install via Library Manager):
# - Wire (built-in)
# - SPI (built-in)
# - SD (built-in)
# - I2Cdev by Jeff Rowberg

# Or use PlatformIO:
pip install platformio
pio lib install "jrowberg/I2Cdevlib-MPU6050"
```

### Prerequisites — Tools

- Soldering iron (temperature-controlled, fine tip)
- Digital multimeter
- 3S/4S LiPo charger
- M2 / M3 hex drivers
- Oscilloscope (highly recommended for DSHOT validation)
- USB-C to USB-A cable (for flashing)

### Step-by-Step Assembly

#### 1. Frame Assembly

1. Lay out both CF bottom plates. Thread M3 × 8mm bolts through the arm mounting holes before assembling (they become inaccessible after).
2. Slide CF arms into the frame slots. Torque M3 bolts to ~1.5 N·m. **Do not over-torque** — CF is brittle at thread interfaces.
3. Install 30.5mm standoffs (M3) in the four stack mounting points.
4. Install the top plate loosely — tighten after electronics are routed.

#### 2. Motor Installation

1. Thread motor wires through the arm channels before mounting.
2. Use M3 × 5mm low-profile bolts. Apply a small drop of threadlocker (blue Loctite) on each bolt.
3. Torque to 1.2 N·m.
4. **Verify rotation direction**: Motors 1 and 4 CCW; motors 2 and 3 CW. Swap any two motor phase wires to reverse direction.

#### 3. ESC Wiring

1. Solder positive (red) and negative (black) ESC power leads to the PDB or directly to the battery lead PCB.
2. Solder 1000µF / 25V low-ESR capacitor across the positive and negative battery pads (as close to the connector as possible). This suppresses voltage spikes.
3. Connect ESC signal wires to FC per the pinout table above.

#### 4. Flight Controller Stack

1. Press rubber grommets into the four FC mounting holes.
2. Mount FC on M3 standoffs through the grommets (vibration isolation).
3. Orient FC so the forward arrow aligns with frame front (motor 1/2 side).
4. Solder 5V regulated line from ESC/BEC to FC VCC and GND.

#### 5. IMU Mounting

> **Critical:** The MPU-6050 must be mounted rigidly with minimal vibration transmission. Use dual-sided foam tape rated for vibration damping. Mount the IMU flat on the FC with the chip's X-axis pointing forward.

1. Clean surface with IPA.
2. Apply 1mm thick 3M VHB foam tape.
3. Press MPU-6050 board firmly. Allow 30 minutes cure time before flying.

#### 6. Receiver & Video System

1. Mount X8R receiver to the underside of the top plate with double-sided tape.
2. Route both diversity antennas perpendicular to each other (ideally at 90°).
3. Connect SBUS out (orange wire on X8R) to FC PA10.
4. Mount Runcam Swift 2 in the front camera mount, tilt 20–30° for forward-flight FPV.
5. Wire VTX power through a capacitor-filtered line. Set VTX to 25mW until full range testing complete.

---

## 📐 Calibration Procedure

### 1. ESC Calibration (BLHeli_32)

```
1. Connect ESCs to BLHeli32 Suite via USB passthrough on FC.
2. Read ESC settings. Verify:
   - Demag compensation: HIGH
   - Motor timing: MEDIUM (24°)
   - RCP_PWM_FREQ: DSHOT300
   - Low RPM power protection: ON
3. Motor direction (bidirectional): set via BLHeli, not wire swap.
4. Write settings. Disconnect USB.
```

### 2. Accelerometer Calibration

Place the quad on a level surface and run the calibration routine:

```cpp
// In Arduino Serial Monitor, send: 'c'
// The FC will collect 500 samples and compute offsets.
// Output:
//   AccX offset: -142
//   AccY offset: +87
//   AccZ offset: +16384 (1g)
// These values are saved to EEPROM automatically.
```

### 3. Gyroscope Calibration

The gyro is calibrated automatically at every power-on if the quad is motionless for the first 3 seconds. Status LED blinks rapidly during calibration.

### 4. RC Transmitter Calibration

```
1. Bind receiver to transmitter (FrSky D16 binding procedure).
2. Set transmitter channel order: TAER (Throttle, Aileron, Elevator, Rudder).
3. In config.h, verify:
   #define SBUS_THROTTLE_CH  0
   #define SBUS_ROLL_CH      1
   #define SBUS_PITCH_CH     2
   #define SBUS_YAW_CH       3
   #define SBUS_ARM_CH       4
4. Set all channel trims to zero.
5. Set throttle endpoint to 1000–2000µs range.
```

### 5. Motor Direction Verification

```
1. Remove propellers.
2. Arm the quad (hold throttle-low + yaw-right for 3 seconds).
3. Advance throttle very slightly.
4. Verify motor spin directions against the motor layout diagram.
5. Disarm (throttle-low + yaw-left).
```

---

## 🎛 PID Tuning

### Baseline PID Values (v1.3.0)

These values were found via systematic step-response analysis logged via the blackbox. They fly well on stock HQProp 5×4.5×3 at ~640g AUW.

| Axis | Kp | Ki | Kd | F (D-filter Hz) |
|---|---|---|---|---|
| Roll (rate) | 42.0 | 80.0 | 18.0 | 90 |
| Pitch (rate) | 46.0 | 85.0 | 20.0 | 90 |
| Yaw (rate) | 60.0 | 120.0 | 0.0 | — |
| Roll (angle outer) | 5.5 | 0.0 | 0.0 | — |
| Pitch (angle outer) | 5.5 | 0.0 | 0.0 | — |

### Tuning Procedure

```
STEP 1 — Zero all I and D terms.
  Roll rate: P=20, I=0, D=0
  
STEP 2 — Tune P (Roll/Pitch first):
  Increase P until quad oscillates on quick roll flicks.
  Back off 20%.
  
STEP 3 — Add D:
  Increase D until oscillations on stick release are damped.
  Watch for D-term buzz (high-frequency motor noise) — reduce if present.
  
STEP 4 — Add I:
  Increase I until sustained roll rate errors are corrected (no drift).
  Too much I → slow periodic oscillation ("I-term windup").
  
STEP 5 — Repeat for Pitch (typically 5–10% higher Kp/Kd than roll).

STEP 6 — Tune Yaw:
  No D required. P and I only.
  Increase P until yaw snaps back on quick inputs.
  
STEP 7 — (Angle mode only) Tune outer loop:
  Increase angle P until the quad holds angle firmly without oscillating.
  Typically 4–7 works for most setups.
```

---

## ✈️ Flight Modes

| Mode | Activation | Behaviour |
|---|---|---|
| **ACRO** | ARM switch default | Rate control only. Quad holds rotational velocity, not angle. Full pilot authority. |
| **ANGLE** | AUX1 high | Outer angle loop engaged. Self-levels when sticks centred. Angle limited to ±45°. |
| **HORIZON** | AUX1 mid | Angle mode at low deflection; acro-like feel at full stick. Smooth blend. |
| **FAILSAFE** | RC link lost > 300ms | Motors to minimum throttle, slow descent. |
| **DISARM** | Stick gesture | Motors stop immediately. |

### Arming Sequence

```
1. Place quad on flat surface.
2. Power on (battery connect).
3. Wait for IMU calibration (LED blinks 3×, then solid).
4. Hold throttle-low + yaw-right for 3 seconds → LED turns green.
5. Advance throttle to fly.

Safety: Will not arm if:
  - Throttle is not at minimum
  - IMU health check failed
  - RSSI < 30%
  - Battery voltage < 14.4V (3.6V/cell)
```

---

## 📊 Simulations

The `simulations/` folder contains a MATLAB/Simulink model of the quadcopter dynamics and the PID control loop. The model was used to pre-tune gains before first flight, reducing bench-tuning time significantly.

### Model Contents

| File | Description |
|---|---|
| `matlab_model.slx` | Full Simulink block diagram (requires MATLAB R2022a+) |
| `control_analysis.m` | Step response analysis, Bode plots, root locus |
| `motor_model.m` | First-order motor thrust model (τ = 35ms) |
| `sensor_noise_model.m` | MPU-6050 noise PSD from datasheet + empirical |

### Running the Analysis

```matlab
% In MATLAB:
cd simulations/
run('control_analysis.m')

% Outputs:
%  - Step response plot (roll axis)
%  - Phase margin / gain margin of open-loop system
%  - Closed-loop Bode plot
%  - Comparison of D-filter bandwidth effects (30Hz vs 90Hz vs 150Hz)
```

### Key Results from Simulation

- **Phase margin:** 58° at Kp=42 (well-damped)
- **Gain margin:** 14 dB  
- **Bandwidth (-3dB):** 48 Hz (roll rate loop)
- **Step response overshoot:** 8.3% (target < 10%)
- **Settling time (2%):** 42 ms

---

## 📈 Flight Data & Results

Flight test data is logged to the SD card in CSV format. Sample data from test session `2024-11-14` is in `docs/flight_test_data.csv`.

### Performance Metrics (v1.3.0)

| Metric | Value | Condition |
|---|---|---|
| Hover throttle | 38% | 640g AUW, 4S |
| Max roll rate | 720 °/s | Acro, full stick |
| Max pitch rate | 680 °/s | Acro, full stick |
| Angle hold accuracy | ±0.8° | Still air, ANGLE mode |
| Yaw authority | Full 360° rotation in 0.7s | |
| Flight time (hover) | 7:40 min | 1500mAh 4S |
| Flight time (sport) | 4:15 min | 1500mAh 4S |
| Max speed (estimated) | ~120 km/h | GPS-less, back-calculated |

### Blackbox Log Format

```csv
timestamp_us, roll_setpoint, pitch_setpoint, yaw_setpoint,
roll_angle, pitch_angle, yaw_angle,
roll_rate, pitch_rate, yaw_rate,
motor1, motor2, motor3, motor4,
pid_roll_p, pid_roll_i, pid_roll_d,
vbat_mv, rssi_pct
```

---

## 🐛 Troubleshooting

### Quad flips immediately on takeoff
→ Motor rotation direction incorrect. Check motor layout diagram and reverse any two phase wires on offending motors.

### Oscillations on roll/pitch axis
→ PID P-term too high. Reduce Kp by 15%. Check IMU mounting for vibration (D-term noise).

### Yaw drift during hover
→ Yaw I-term too low. Increase from baseline. Also check all props are balanced.

### Motors stutter at low throttle
→ BLHeli demag compensation too low. Set to HIGH. Check battery voltage under load.

### SBUS signal not detected
→ Verify X8R is bound and in D16 mode. Check PA10 wiring. Ensure SBUS is inverted — the STM32 USART in SBUS mode uses hardware inversion. See `receiver.cpp`.

### IMU not found (I²C error at 0x68)
→ Check SDA/SCL connections. Confirm pull-up resistors (4.7kΩ) are present on the I²C bus. Check AD0 pin tied LOW.

### Blackbox not logging
→ Check SD card is FAT32 formatted, ≤32GB. Verify SPI wiring. Check CS pin defined correctly in `config.h`.

### Failsafe triggering randomly
→ RSSI dropping due to antenna placement. Reposition antennas to vertical and away from CF frame (CF is RF-opaque). Check VTX interference — reduce VTX power during range testing.

---

## 🤝 Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for development setup, code style guide, and pull request process.

All contributions — firmware improvements, simulation refinements, documentation, hardware modifications — are welcome.

---

## 📜 Changelog

### v1.3.0 (2024-11-15)
- Added Mahony AHRS replacing complementary filter → better dynamic angle estimation
- DSHOT300 replaces analogue PWM → 1ms latency reduction on motor response
- Added blackbox logging at 200 Hz

### v1.2.0 (2024-09-20)
- Horizon flight mode
- Anti-windup clamping on I-term
- Battery voltage monitoring + OLED display

### v1.1.0 (2024-08-01)
- Angle flight mode with outer PID loop
- SBUS parsing (replaced PWM capture)
- Gyro temperature compensation

### v1.0.0 (2024-07-10)
- First stable flying build
- Acro mode only

---

## 📄 License

This project is licensed under the **MIT License** — see [LICENSE](LICENSE) for details.

---

<div align="center">

Built with ❤️, carbon fibre, and a lot of burned motor mounts.

**Eagle-1 — Designed to Fly, Built to Last.**

</div>
