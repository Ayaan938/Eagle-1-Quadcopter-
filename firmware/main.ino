/**
 * @file main.ino
 * @brief Eagle-1 Quadcopter — Main Firmware Entry Point
 *
 * Implements the main task scheduler, arming/disarming state machine,
 * SBUS receiver parsing, motor mixing, and coordinates all subsystems.
 *
 * Architecture:
 *   - All timing is derived from a 1 kHz hardware timer interrupt (TIM1)
 *   - IMU read + AHRS update: 1000 Hz
 *   - PID compute + motor output: 500 Hz
 *   - Blackbox log: 200 Hz
 *   - Telemetry TX: 50 Hz
 *   - Battery monitor: 10 Hz
 *
 * @author  Eagle-1 Project
 * @version 1.3.0
 * @date    2024-11-15
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>

#include "config.h"
#include "imu_filter.h"
#include "pid_controller.h"

// ============================================================
//  FLIGHT MODE ENUM
// ============================================================
typedef enum {
    MODE_ACRO    = 0,
    MODE_ANGLE   = 1,
    MODE_HORIZON = 2,
} FlightMode_t;

// ============================================================
//  ARM STATE MACHINE
// ============================================================
typedef enum {
    STATE_DISARMED    = 0,
    STATE_ARMING      = 1,
    STATE_ARMED       = 2,
    STATE_FAILSAFE    = 3,
} ArmState_t;

// ============================================================
//  GLOBAL OBJECTS
// ============================================================
ImuFilter   imu(MAHONY_KP, MAHONY_KI);
FlightPID   flightPID;

// ============================================================
//  GLOBAL STATE VARIABLES
// ============================================================

// RC channels (converted to µs, 1000–2000)
static uint16_t rc_ch[16] = {0};
static bool     rc_valid   = false;
static uint32_t rc_last_ms = 0;

// Current flight state
static ArmState_t   arm_state  = STATE_DISARMED;
static FlightMode_t flight_mode = MODE_ACRO;

// Arming gesture timer
static uint32_t arm_gesture_start_ms = 0;
static bool     arm_gesture_active   = false;

// IMU data
static ImuRawData_t    imu_raw;
static ImuScaledData_t imu_scaled;

// Attitude
static float roll_angle  = 0.0f;
static float pitch_angle = 0.0f;
static float yaw_angle   = 0.0f;
static float roll_rate   = 0.0f;
static float pitch_rate  = 0.0f;
static float yaw_rate    = 0.0f;

// Motor outputs (DSHOT throttle, 48–2047)
static uint16_t motor_output[4] = {0, 0, 0, 0};

// Battery voltage (millivolts)
static uint32_t vbat_mv = 15000;

// Timing
static uint32_t last_imu_us      = 0;
static uint32_t last_pid_us      = 0;
static uint32_t last_blackbox_us = 0;
static uint32_t last_telem_us    = 0;
static uint32_t last_battery_us  = 0;

// Loop counter (for scheduling)
static uint32_t loop_count = 0;

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================
void parseSBUS();
void updateFlightMode();
void updateArmStateMachine();
void computeFlightControl(float dt);
void mixMotors(float throttle, float roll_out, float pitch_out, float yaw_out);
void writeMotors();
void disarmMotors();
void updateBattery();
void blinkStatus(uint8_t n, uint16_t on_ms, uint16_t off_ms);
float mapf(float x, float in_min, float in_max, float out_min, float out_max);
float applyDeadband(float val, float deadband, float center);

// ============================================================
//  SETUP
// ============================================================

void setup() {
    // --------------------------------------------------------
    //  Pin Configuration
    // --------------------------------------------------------
    pinMode(STATUS_LED_PIN, OUTPUT);
    pinMode(ARM_SWITCH_PIN, INPUT_PULLUP);
    digitalWrite(STATUS_LED_PIN, LOW);

    // --------------------------------------------------------
    //  Serial (debug or telemetry)
    // --------------------------------------------------------
#if DEBUG_MODE
    Serial.begin(SERIAL_BAUD);
    while (!Serial) {}
    Serial.println(F("Eagle-1 Quadcopter v1.3.0"));
    Serial.println(F("Initialising..."));
#endif

    // --------------------------------------------------------
    //  I²C (IMU + Baro)
    // --------------------------------------------------------
    Wire.begin();
    Wire.setClock(400000);

    // --------------------------------------------------------
    //  IMU Initialisation
    // --------------------------------------------------------
    digitalWrite(STATUS_LED_PIN, HIGH);
    if (!imu.begin()) {
#if DEBUG_MODE
        Serial.println(F("ERROR: MPU-6050 not found! Check I2C wiring."));
#endif
        // Blink rapidly forever — hardware fault
        while (true) {
            blinkStatus(10, 50, 50);
            delay(500);
        }
    }
#if DEBUG_MODE
    Serial.println(F("MPU-6050 OK"));
#endif
    digitalWrite(STATUS_LED_PIN, LOW);

    // --------------------------------------------------------
    //  Gyro Calibration (quad must be still)
    // --------------------------------------------------------
    blinkStatus(3, 100, 100);
    delay(200);

    bool calib_ok = imu.calibrateGyro();
    if (!calib_ok) {
#if DEBUG_MODE
        Serial.println(F("WARNING: Gyro calibration rejected (movement detected). Retrying..."));
#endif
        delay(1000);
        calib_ok = imu.calibrateGyro();
    }

    if (calib_ok) {
#if DEBUG_MODE
        Serial.println(F("Gyro calibration OK"));
#endif
        blinkStatus(3, 200, 100);  // 3 slow blinks = ready
    } else {
#if DEBUG_MODE
        Serial.println(F("ERROR: Gyro calibration failed! Place quad on flat surface."));
#endif
        blinkStatus(6, 50, 50);
    }

    // --------------------------------------------------------
    //  SBUS Receiver (inverted UART — FrSky SBUS)
    // --------------------------------------------------------
    // STM32 USART1 with hardware inversion for SBUS
    Serial1.begin(100000, SERIAL_8E2);  // 100kbaud, 8 data, even parity, 2 stop bits

    // --------------------------------------------------------
    //  Motor outputs — all zero on startup
    // --------------------------------------------------------
    // DSHOT: all channels to 0 (disarmed command)
    disarmMotors();

    // --------------------------------------------------------
    //  PID Reset
    // --------------------------------------------------------
    flightPID.resetAll();

    // --------------------------------------------------------
    //  Timing seed
    // --------------------------------------------------------
    last_imu_us      = micros();
    last_pid_us      = micros();
    last_blackbox_us = micros();
    last_telem_us    = micros();
    last_battery_us  = micros();

    // --------------------------------------------------------
    //  Ready
    // --------------------------------------------------------
    digitalWrite(STATUS_LED_PIN, HIGH);
    delay(500);
    digitalWrite(STATUS_LED_PIN, LOW);

#if DEBUG_MODE
    Serial.println(F("Eagle-1 Ready. Waiting for arm signal."));
#endif
}

// ============================================================
//  MAIN LOOP
// ============================================================

void loop() {
    uint32_t now_us = micros();
    loop_count++;

    // --------------------------------------------------------
    //  IMU task — 1000 Hz
    // --------------------------------------------------------
    if ((now_us - last_imu_us) >= IMU_PERIOD_US) {
        float dt_imu = (float)(now_us - last_imu_us) * 1e-6f;
        last_imu_us = now_us;

        // Read raw sensor data
        imu.readRaw(imu_raw);
        imu.scaleData(imu_raw, imu_scaled);

        // Run Mahony AHRS
        imu.update(
            imu_scaled.gyro_rps[0],
            imu_scaled.gyro_rps[1],
            imu_scaled.gyro_rps[2],
            imu_scaled.accel_ms2[0],
            imu_scaled.accel_ms2[1],
            imu_scaled.accel_ms2[2],
            dt_imu
        );

        // Cache Euler angles and rates
        const EulerAngles_t &angles = imu.getAngles();
        roll_angle  = angles.roll;
        pitch_angle = angles.pitch;
        yaw_angle   = angles.yaw;

        // Gyro rates in °/s for PID inner loop
        float gx, gy, gz;
        imu.getGyroRates(gx, gy, gz);
        roll_rate  = gx * RAD_TO_DEG;
        pitch_rate = gy * RAD_TO_DEG;
        yaw_rate   = gz * RAD_TO_DEG;
    }

    // --------------------------------------------------------
    //  RC / SBUS parse — runs whenever bytes available
    // --------------------------------------------------------
    if (Serial1.available() >= 25) {
        parseSBUS();
    }

    // --------------------------------------------------------
    //  Arm state machine & flight mode update
    // --------------------------------------------------------
    updateArmStateMachine();
    updateFlightMode();

    // --------------------------------------------------------
    //  PID + Motor output — 500 Hz
    // --------------------------------------------------------
    if ((now_us - last_pid_us) >= PID_PERIOD_US) {
        float dt_pid = (float)(now_us - last_pid_us) * 1e-6f;
        last_pid_us = now_us;

        if (arm_state == STATE_ARMED) {
            computeFlightControl(dt_pid);
            writeMotors();
        } else if (arm_state == STATE_FAILSAFE) {
            // Slow descent: fixed throttle, all axis errors = 0
            uint16_t fs_throttle = FAILSAFE_THROTTLE;
            for (int i = 0; i < 4; i++) {
                motor_output[i] = map(fs_throttle, 1000, 2000, DSHOT_MIN_THROTTLE, DSHOT_MAX_THROTTLE);
            }
            writeMotors();
        } else {
            disarmMotors();
        }
    }

    // --------------------------------------------------------
    //  Battery monitor — 10 Hz
    // --------------------------------------------------------
    if ((now_us - last_battery_us) >= (1000000UL / BATTERY_HZ)) {
        last_battery_us = now_us;
        updateBattery();
    }

    // --------------------------------------------------------
    //  Status LED management
    // --------------------------------------------------------
    static uint32_t led_last_us = 0;
    if ((now_us - led_last_us) >= 500000UL) {  // 500ms period = 1 Hz blink
        led_last_us = now_us;
        if (arm_state == STATE_ARMED) {
            digitalWrite(STATUS_LED_PIN, HIGH);  // Solid on when armed
        } else if (arm_state == STATE_FAILSAFE) {
            digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));  // Fast blink
        } else {
            static bool led_state = false;
            led_state = !led_state;
            digitalWrite(STATUS_LED_PIN, led_state);  // Slow blink when disarmed
        }
    }
}

// ============================================================
//  FLIGHT CONTROL COMPUTATION
// ============================================================

void computeFlightControl(float dt) {
    // --------------------------------------------------------
    //  Translate RC inputs to setpoints
    // --------------------------------------------------------
    float throttle_us = (float)rc_ch[SBUS_THROTTLE_CH];  // 1000–2000 µs
    float roll_us     = (float)rc_ch[SBUS_ROLL_CH];
    float pitch_us    = (float)rc_ch[SBUS_PITCH_CH];
    float yaw_us      = (float)rc_ch[SBUS_YAW_CH];

    // Apply deadband to roll/pitch/yaw sticks
    roll_us  = applyDeadband(roll_us,  STICK_DEADBAND_US, RC_MID_US);
    pitch_us = applyDeadband(pitch_us, STICK_DEADBAND_US, RC_MID_US);
    yaw_us   = applyDeadband(yaw_us,   STICK_DEADBAND_US, RC_MID_US);

    // Map to rate setpoints [°/s]
    float roll_sp_dps  = mapf(roll_us,  RC_MIN_US, RC_MAX_US, -MAX_ROLL_RATE_DPS,  MAX_ROLL_RATE_DPS);
    float pitch_sp_dps = mapf(pitch_us, RC_MIN_US, RC_MAX_US, -MAX_PITCH_RATE_DPS, MAX_PITCH_RATE_DPS);
    float yaw_sp_dps   = mapf(yaw_us,   RC_MIN_US, RC_MAX_US, -MAX_YAW_RATE_DPS,   MAX_YAW_RATE_DPS);

    // Angle setpoints (in ANGLE mode — RC maps to target angle)
    float roll_angle_sp  = mapf(roll_us,  RC_MIN_US, RC_MAX_US, -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
    float pitch_angle_sp = mapf(pitch_us, RC_MIN_US, RC_MAX_US, -MAX_ANGLE_DEG, MAX_ANGLE_DEG);

    // HORIZON mode: blend angle at stick centre, rate at extremes
    if (flight_mode == MODE_HORIZON) {
        float roll_blend  = fabsf(roll_us  - RC_MID_US) / (RC_MAX_US - RC_MID_US);
        float pitch_blend = fabsf(pitch_us - RC_MID_US) / (RC_MAX_US - RC_MID_US);
        // At 0 deflection: pure angle mode. At full deflection: pure rate mode.
        roll_sp_dps  = roll_blend  * roll_sp_dps  + (1.0f - roll_blend)  * 0.0f;
        pitch_sp_dps = pitch_blend * pitch_sp_dps + (1.0f - pitch_blend) * 0.0f;
    }

    bool angle_mode = (flight_mode == MODE_ANGLE || flight_mode == MODE_HORIZON);

    // --------------------------------------------------------
    //  Run PID loops
    // --------------------------------------------------------
    flightPID.compute(
        roll_sp_dps,  pitch_sp_dps,  yaw_sp_dps,
        roll_rate,    pitch_rate,    yaw_rate,
        roll_angle,   pitch_angle,
        roll_angle_sp, pitch_angle_sp,
        angle_mode,
        dt
    );

    // --------------------------------------------------------
    //  Motor mixing
    // --------------------------------------------------------
    mixMotors(throttle_us,
              flightPID.getRollOutput(),
              flightPID.getPitchOutput(),
              flightPID.getYawOutput());
}

// ============================================================
//  MOTOR MIXER — X-frame
// ============================================================

void mixMotors(float throttle_us, float roll_out, float pitch_out, float yaw_out) {
    // Map throttle from µs to DSHOT scale (0–100% of DSHOT range)
    float thr = mapf(throttle_us, RC_MIN_US, RC_MAX_US,
                     DSHOT_MIN_THROTTLE, DSHOT_MAX_THROTTLE);

    // X-frame mixing matrix
    float m1 = thr + MOTOR_MIXER_FL_ROLL * roll_out + MOTOR_MIXER_FL_PITCH * pitch_out + MOTOR_MIXER_FL_YAW * yaw_out;
    float m2 = thr + MOTOR_MIXER_FR_ROLL * roll_out + MOTOR_MIXER_FR_PITCH * pitch_out + MOTOR_MIXER_FR_YAW * yaw_out;
    float m3 = thr + MOTOR_MIXER_RL_ROLL * roll_out + MOTOR_MIXER_RL_PITCH * pitch_out + MOTOR_MIXER_RL_YAW * yaw_out;
    float m4 = thr + MOTOR_MIXER_RR_ROLL * roll_out + MOTOR_MIXER_RR_PITCH * pitch_out + MOTOR_MIXER_RR_YAW * yaw_out;

    // Clamp to valid DSHOT range
    auto clampMotor = [](float v) -> uint16_t {
        if (v < DSHOT_MIN_THROTTLE) return DSHOT_MIN_THROTTLE;
        if (v > DSHOT_MAX_THROTTLE) return DSHOT_MAX_THROTTLE;
        return (uint16_t)v;
    };

    motor_output[0] = clampMotor(m1);
    motor_output[1] = clampMotor(m2);
    motor_output[2] = clampMotor(m3);
    motor_output[3] = clampMotor(m4);
}

// ============================================================
//  SBUS PARSER  (FrSky X8R, 25-byte frame)
// ============================================================

void parseSBUS() {
    static uint8_t sbus_buf[25];
    static uint8_t sbus_idx = 0;

    while (Serial1.available()) {
        uint8_t byte = Serial1.read();

        // Synchronise on start byte 0x0F
        if (sbus_idx == 0 && byte != 0x0F) continue;
        // End byte should be 0x00
        if (sbus_idx == 24 && byte != 0x00) { sbus_idx = 0; continue; }

        sbus_buf[sbus_idx++] = byte;

        if (sbus_idx == 25) {
            sbus_idx = 0;

            // Decode 16 channels from 11 bits each, packed into bytes 1–22
            // SBUS bit-packing: channels are packed LSB-first, 11 bits each
            uint8_t *d = &sbus_buf[1];

            uint16_t raw[16];
            raw[0]  = ((d[0]       | d[1]  << 8) & 0x07FF);
            raw[1]  = ((d[1]  >> 3 | d[2]  << 5) & 0x07FF);
            raw[2]  = ((d[2]  >> 6 | d[3]  << 2 | d[4] << 10) & 0x07FF);
            raw[3]  = ((d[4]  >> 1 | d[5]  << 7) & 0x07FF);
            raw[4]  = ((d[5]  >> 4 | d[6]  << 4) & 0x07FF);
            raw[5]  = ((d[6]  >> 7 | d[7]  << 1 | d[8] << 9)  & 0x07FF);
            raw[6]  = ((d[8]  >> 2 | d[9]  << 6) & 0x07FF);
            raw[7]  = ((d[9]  >> 5 | d[10] << 3) & 0x07FF);
            raw[8]  = ((d[11]      | d[12] << 8) & 0x07FF);
            raw[9]  = ((d[12] >> 3 | d[13] << 5) & 0x07FF);
            raw[10] = ((d[13] >> 6 | d[14] << 2 | d[15] << 10) & 0x07FF);
            raw[11] = ((d[15] >> 1 | d[16] << 7) & 0x07FF);
            raw[12] = ((d[16] >> 4 | d[17] << 4) & 0x07FF);
            raw[13] = ((d[17] >> 7 | d[18] << 1 | d[19] << 9)  & 0x07FF);
            raw[14] = ((d[19] >> 2 | d[20] << 6) & 0x07FF);
            raw[15] = ((d[20] >> 5 | d[21] << 3) & 0x07FF);

            // Convert from SBUS range (172–1811) to µs (1000–2000)
            for (int i = 0; i < 16; i++) {
                rc_ch[i] = map(raw[i], SBUS_MIN, SBUS_MAX, RC_MIN_US, RC_MAX_US);
                rc_ch[i] = constrain(rc_ch[i], RC_MIN_US, RC_MAX_US);
            }

            // Check failsafe flag (byte 23, bit 3)
            bool sbus_failsafe = (sbus_buf[23] & 0x08) != 0;
            rc_valid = !sbus_failsafe;
            rc_last_ms = millis();
        }
    }
}

// ============================================================
//  FLIGHT MODE UPDATE
// ============================================================

void updateFlightMode() {
    if (!rc_valid) return;

    uint16_t mode_ch = rc_ch[SBUS_MODE_CH];

    if (mode_ch < 1200) {
        flight_mode = MODE_ACRO;
    } else if (mode_ch > 1700) {
        flight_mode = MODE_HORIZON;
    } else {
        flight_mode = MODE_ANGLE;
    }
}

// ============================================================
//  ARM STATE MACHINE
// ============================================================

void updateArmStateMachine() {
    uint32_t now_ms = millis();

    // Failsafe check
    if (rc_valid && (now_ms - rc_last_ms) > RC_TIMEOUT_MS) {
        rc_valid = false;
    }

    if (arm_state == STATE_ARMED && !rc_valid) {
        arm_state = STATE_FAILSAFE;
        flightPID.resetAll();
        return;
    }

    if (arm_state == STATE_FAILSAFE && rc_valid) {
        // Recover from failsafe only if throttle is at minimum
        if (rc_ch[SBUS_THROTTLE_CH] <= THROTTLE_ARM_MAX) {
            arm_state = STATE_DISARMED;
        }
        return;
    }

    if (!rc_valid) return;

    bool arm_switch_on = (rc_ch[SBUS_ARM_CH] > RC_MID_US);
    bool throttle_low  = (rc_ch[SBUS_THROTTLE_CH] <= THROTTLE_ARM_MAX);
    bool yaw_right     = (rc_ch[SBUS_YAW_CH] > ARM_YAW_THRESHOLD);
    bool yaw_left      = (rc_ch[SBUS_YAW_CH] < DISARM_YAW_THRESHOLD);

    switch (arm_state) {
        case STATE_DISARMED:
            if (arm_switch_on && throttle_low && yaw_right) {
                if (!arm_gesture_active) {
                    arm_gesture_active  = true;
                    arm_gesture_start_ms = now_ms;
                } else if ((now_ms - arm_gesture_start_ms) >= ARM_GESTURE_HOLD_MS) {
                    // Safety pre-checks
                    if (imu.isHealthy() &&
                        vbat_mv >= (uint32_t)(VBAT_WARNING_PER_CELL * VBAT_CELLS * 1000)) {
                        flightPID.resetAll();
                        arm_state = STATE_ARMED;
                        arm_gesture_active = false;
#if DEBUG_MODE
                        Serial.println(F("*** ARMED ***"));
#endif
                    }
                }
            } else {
                arm_gesture_active = false;
            }
            break;

        case STATE_ARMED:
            // Disarm on: switch off, OR throttle-low + yaw-left gesture
            if (!arm_switch_on) {
                arm_state = STATE_DISARMED;
                flightPID.resetAll();
                disarmMotors();
#if DEBUG_MODE
                Serial.println(F("*** DISARMED (switch) ***"));
#endif
            } else if (throttle_low && yaw_left) {
                arm_state = STATE_DISARMED;
                flightPID.resetAll();
                disarmMotors();
#if DEBUG_MODE
                Serial.println(F("*** DISARMED (gesture) ***"));
#endif
            }
            break;

        default:
            break;
    }
}

// ============================================================
//  DSHOT OUTPUT (simplified bit-bang — hardware timer preferred)
// ============================================================

/**
 * Sends a DSHOT300 frame to all 4 motors simultaneously.
 * In production firmware this should use DMA + timer compare,
 * but this bit-bang version works for validation and lower-speed MCUs.
 *
 * DSHOT300: 300 kbits/s → bit period = 3.33µs
 *   Bit 0: high for 1.25µs, low for 2.08µs
 *   Bit 1: high for 2.50µs, low for 0.83µs
 */
static void dshotSend(uint8_t motor_pin, uint16_t value, bool telemetry) {
    // Build 16-bit frame: [11-bit throttle][1-bit telemetry][4-bit CRC]
    uint16_t packet = (value << 1) | (telemetry ? 1 : 0);

    // Calculate CRC (XOR of nibbles)
    uint8_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
    packet = (packet << 4) | crc;

    // Transmit 16 bits MSB first
    noInterrupts();
    for (int bit = 15; bit >= 0; bit--) {
        bool b = (packet >> bit) & 1;
        if (b) {
            // Bit 1: high ~2.5µs, low ~0.83µs
            digitalWrite(motor_pin, HIGH);
            delayMicroseconds(2);
            digitalWrite(motor_pin, LOW);
            delayMicroseconds(1);
        } else {
            // Bit 0: high ~1.25µs, low ~2.08µs
            digitalWrite(motor_pin, HIGH);
            // ~1µs high
            digitalWrite(motor_pin, LOW);
            delayMicroseconds(2);
        }
    }
    interrupts();
}

void writeMotors() {
    dshotSend(MOTOR1_PIN, motor_output[0], false);
    dshotSend(MOTOR2_PIN, motor_output[1], false);
    dshotSend(MOTOR3_PIN, motor_output[2], false);
    dshotSend(MOTOR4_PIN, motor_output[3], false);
}

void disarmMotors() {
    // DSHOT command 0 = disarm / stop
    dshotSend(MOTOR1_PIN, 0, false);
    dshotSend(MOTOR2_PIN, 0, false);
    dshotSend(MOTOR3_PIN, 0, false);
    dshotSend(MOTOR4_PIN, 0, false);
}

// ============================================================
//  BATTERY MONITOR
// ============================================================

void updateBattery() {
    uint16_t adc_raw = analogRead(VBAT_ADC_PIN);  // 12-bit ADC
    float adc_voltage = (float)adc_raw * VBAT_ADC_REF_V / VBAT_ADC_RESOLUTION;
    float vbat = adc_voltage / VBAT_DIVIDER_RATIO;
    vbat_mv = (uint32_t)(vbat * 1000.0f);

    float v_per_cell = vbat / (float)VBAT_CELLS;

    if (v_per_cell < VBAT_CRITICAL_PER_CELL && arm_state == STATE_ARMED) {
#if DEBUG_MODE
        Serial.println(F("CRITICAL: Battery voltage low — disarming!"));
#endif
        arm_state = STATE_DISARMED;
        flightPID.resetAll();
        disarmMotors();
    }
}

// ============================================================
//  UTILITY FUNCTIONS
// ============================================================

float mapf(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

float applyDeadband(float val, float deadband, float center) {
    if (fabsf(val - center) < deadband) return center;
    return val;
}

void blinkStatus(uint8_t n, uint16_t on_ms, uint16_t off_ms) {
    for (uint8_t i = 0; i < n; i++) {
        digitalWrite(STATUS_LED_PIN, HIGH);
        delay(on_ms);
        digitalWrite(STATUS_LED_PIN, LOW);
        delay(off_ms);
    }
}
