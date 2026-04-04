# Changelog

---

## [1.3.0] — 2024-11-15

finally got the mahony filter working properly. took way longer than expected
mostly because i was confusing body-frame and world-frame gravity vectors
like an idiot. quaternion math is not fun at 2am.

### Added
- Mahony AHRS (replaces the complementary filter that was drifting like crazy)
- DSHOT300 — no more ESC recalibration every time i change something
- blackbox logging to SD card, 200Hz. finally have real data to tune with
- gyro temperature compensation — polynomial fit from bench data

### Changed
- PID gains retuned (see config.h — old gains in comments for reference)
- D LPF raised to 90Hz. was too aggressive at 70, response felt sluggish
- SBUS parsing now interrupt-driven. less jitter on RC input

### Fixed
- yaw I-term windup during fast pirouettes — was getting horrible oscillations
  after stopping. added proper anti-windup clamp, seems fixed
- ESC init timing issue on cold boot. was random, very annoying to debug

---

## [1.2.0] — 2024-09-20

added horizon mode mostly because a friend asked for it. works okay.
battery monitoring is more useful than i expected, saved one pack already.

### Added
- Horizon mode (AUX1 mid)
- anti-windup on I-term — should have done this from the start
  was causing massive oscillations after any aggressive move
- battery voltage ADC + OLED readout

### Changed
- arm gesture: now throttle-low + yaw-right for 3s. old gesture was too easy
  to trigger accidentally on landing
- LED blink codes for flight mode

### Known issues
- horizon mode blending feels a bit abrupt at the transition point, TODO

---

## [1.1.0] — 2024-08-01

SBUS is so much better than PWM capture. should have started with this.

### Added
- angle mode (outer PID loop). works but gains need more work
- SBUS input
- basic gyro temp compensation (linear fit, good enough for now)
- MSP telemetry on USART2

### Fixed
- throttle-yaw coupling at high throttle. mixer scale was wrong

---

## [1.0.0] — 2024-07-10

it flies! barely, but it flies. acro only for now.
first outdoor flight was terrifying. gains way too high, very twitchy.
backed everything off 30% and it became manageable.

- MPU-6050 complementary filter
- PWM RC input (6ch)
- PWM ESC output at 50Hz
- acro mode only
