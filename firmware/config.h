// config.h — Eagle-1 master config
// edit this before flashing. most tuning lives here.
// v1.3.0 — updated nov 2024

#ifndef EAGLE1_CONFIG_H
#define EAGLE1_CONFIG_H

// --------------------------------------------------------
// build flags
// --------------------------------------------------------

#define DEBUG_MODE          0   // serial debug (kills blackbox uart if enabled)
#define BLACKBOX_ENABLED    1
#define TELEMETRY_ENABLED   1
#define BARO_ENABLED        1   // BMP280 — set 0 if not soldered

// --------------------------------------------------------
// hardware
// --------------------------------------------------------

// STM32F411 blackpill @ 100MHz
#define MCU_STM32F411
#define F_CPU_MHZ   100

// --------------------------------------------------------
// pin definitions
// --------------------------------------------------------

// IMU — MPU-6050 on I2C1
#define IMU_SCL_PIN     PB6
#define IMU_SDA_PIN     PB7
#define IMU_I2C_ADDR    0x68    // AD0 low
#define IMU_INT_PIN     PA8

// Baro — BMP280 on I2C2
// TODO: move to same bus as IMU at some point, wasted a bus on this
#define BARO_SCL_PIN    PB10
#define BARO_SDA_PIN    PB11
#define BARO_I2C_ADDR   0x76

// SBUS receiver (FrSky X8R)
#define SBUS_RX_PIN     PA10
#define SBUS_TX_PIN     PA9     // not used, sbus is one-way

// telemetry out (MSP)
#define TELEM_TX_PIN    PA2
#define TELEM_RX_PIN    PA3

// SD card — SPI1
#define SD_SCK_PIN      PA5
#define SD_MISO_PIN     PA6
#define SD_MOSI_PIN     PA7
#define SD_CS_PIN       PA4

// motors — DSHOT300 via TIM3 + TIM5
// layout: 1=FL(CCW) 2=FR(CW) 3=RL(CW) 4=RR(CCW)
#define MOTOR1_PIN      PB0
#define MOTOR2_PIN      PB1
#define MOTOR3_PIN      PA0
#define MOTOR4_PIN      PA1

#define ARM_SWITCH_PIN  PC13
#define STATUS_LED_PIN  PC14
#define VBAT_ADC_PIN    PA3     // ADC1_IN3 — shares pin with telem RX, careful

// --------------------------------------------------------
// loop rates
// --------------------------------------------------------

#define IMU_RATE_HZ         1000
#define PID_RATE_HZ         500
#define MOTOR_OUTPUT_HZ     500
#define BLACKBOX_HZ         200
#define TELEMETRY_HZ        50
#define RC_CHECK_HZ         112     // sbus native rate
#define BATTERY_HZ          10

#define IMU_PERIOD_US       (1000000 / IMU_RATE_HZ)
#define PID_PERIOD_US       (1000000 / PID_RATE_HZ)
#define BLACKBOX_PERIOD_US  (1000000 / BLACKBOX_HZ)

// --------------------------------------------------------
// RC / SBUS
// --------------------------------------------------------

#define SBUS_THROTTLE_CH    0
#define SBUS_ROLL_CH        1
#define SBUS_PITCH_CH       2
#define SBUS_YAW_CH         3
#define SBUS_ARM_CH         4
#define SBUS_MODE_CH        5
#define SBUS_BLACKBOX_CH    6   // AUX3 — toggle logging in flight

// raw sbus range
#define SBUS_MIN    172
#define SBUS_MAX    1811
#define SBUS_MID    992

// converted microseconds
#define RC_MIN_US   1000
#define RC_MAX_US   2000
#define RC_MID_US   1500

#define STICK_DEADBAND_US   20  // might need to increase if sticks are noisy

// --------------------------------------------------------
// flight limits
// --------------------------------------------------------

#define MAX_ANGLE_DEG           45.0f
#define MAX_ROLL_RATE_DPS       720.0f
#define MAX_PITCH_RATE_DPS      720.0f
#define MAX_YAW_RATE_DPS        360.0f

#define THROTTLE_MIN            1000
#define THROTTLE_MAX            2000
#define THROTTLE_IDLE           1080    // low enough to not spin fast on ground
#define THROTTLE_ARM_MAX        1050

#define FAILSAFE_THROTTLE       1200    // TODO: actually test this properly
#define RC_TIMEOUT_MS           300

// --------------------------------------------------------
// PID gains — v1.3.0 tune
//
// previous gains (v1.2.0, complementary filter):
//   roll:  kp=38 ki=65 kd=14
//   pitch: kp=41 ki=70 kd=16
//   yaw:   kp=55 ki=100
//
// had to retune completely after switching to mahony — attitude estimates
// are much more stable so the D term can be higher without oscillating
// --------------------------------------------------------

// roll rate
#define PID_ROLL_KP     42.0f
#define PID_ROLL_KI     80.0f
#define PID_ROLL_KD     18.0f

// pitch rate (slightly higher than roll — frame isn't perfectly symmetric)
#define PID_PITCH_KP    46.0f
#define PID_PITCH_KI    85.0f
#define PID_PITCH_KD    20.0f

// yaw — no D, causes resonance on yaw axis with this frame
#define PID_YAW_KP      60.0f
#define PID_YAW_KI      120.0f
#define PID_YAW_KD      0.0f

// outer angle loop (P only)
#define PID_ANGLE_ROLL_KP   5.5f
#define PID_ANGLE_PITCH_KP  5.5f

#define PID_ITERM_MAX       200.0f
#define PID_OUTPUT_MAX      500.0f
#define DTERM_LPF_HZ        90.0f  // was 70, raised after mahony switch

// --------------------------------------------------------
// Mahony AHRS
// --------------------------------------------------------

#define MAHONY_KP           0.5f    // too high and it trusts accel too much
#define MAHONY_KI           0.01f
#define GYRO_BIAS_LIMIT_DPS 5.0f
#define GYRO_CALIB_SAMPLES  500     // ~500ms at 1kHz, keep it still

// --------------------------------------------------------
// motor mixer — X frame
//
//  1(CCW) --- 2(CW)
//    \    +    /
//  3(CW)  --- 4(CCW)
//
//           throttle  roll  pitch  yaw
//  motor1:    +1       -1    +1    +1   FL CCW
//  motor2:    +1       +1    +1    -1   FR CW
//  motor3:    +1       -1    -1    -1   RL CW
//  motor4:    +1       +1    -1    +1   RR CCW
// --------------------------------------------------------

#define MOTOR_MIXER_FL_ROLL     -1.0f
#define MOTOR_MIXER_FL_PITCH    +1.0f
#define MOTOR_MIXER_FL_YAW      +1.0f

#define MOTOR_MIXER_FR_ROLL     +1.0f
#define MOTOR_MIXER_FR_PITCH    +1.0f
#define MOTOR_MIXER_FR_YAW      -1.0f

#define MOTOR_MIXER_RL_ROLL     -1.0f
#define MOTOR_MIXER_RL_PITCH    -1.0f
#define MOTOR_MIXER_RL_YAW      -1.0f

#define MOTOR_MIXER_RR_ROLL     +1.0f
#define MOTOR_MIXER_RR_PITCH    -1.0f
#define MOTOR_MIXER_RR_YAW      +1.0f

// --------------------------------------------------------
// battery
// --------------------------------------------------------

// voltage divider: R1=10k, R2=2.2k -> ratio ~0.18
// measured actual: 0.181 but 0.18 is close enough
#define VBAT_DIVIDER_RATIO      0.18f
#define VBAT_ADC_REF_V          3.3f
#define VBAT_ADC_RESOLUTION     4096

#define VBAT_WARNING_PER_CELL   3.6f
#define VBAT_CRITICAL_PER_CELL  3.4f
#define VBAT_CELLS              4       // 4S

// --------------------------------------------------------
// DSHOT300
// --------------------------------------------------------

// bit period = 3.33us for 300kbps
#define DSHOT_BIT_0_HIGH_NS     1250
#define DSHOT_BIT_1_HIGH_NS     2500
#define DSHOT_BIT_PERIOD_NS     3333
#define DSHOT_FRAME_BITS        16

#define DSHOT_MIN_THROTTLE      48      // 0 = disarm, 48 = min spin
#define DSHOT_MAX_THROTTLE      2047

// --------------------------------------------------------
// arming
// --------------------------------------------------------

#define ARM_YAW_THRESHOLD       1800
#define DISARM_YAW_THRESHOLD    1200
#define ARM_GESTURE_HOLD_MS     3000

// any of these being true will disarm
#define DISARM_ON_THROTTLE_LOW  true
#define DISARM_ON_IMU_FAILURE   true
#define DISARM_ON_RSSI_LOW      true
#define RSSI_DISARM_THRESHOLD   20

// --------------------------------------------------------
// misc
// --------------------------------------------------------

#define SERIAL_BAUD     115200

#define BLACKBOX_HEADER \
    "ts_us,roll_sp,pitch_sp,yaw_sp,roll_ang,pitch_ang,yaw_ang," \
    "roll_rate,pitch_rate,yaw_rate,m1,m2,m3,m4," \
    "pid_rp,pid_ri,pid_rd,pid_pp,pid_pi,pid_pd,vbat_mv,rssi_pct\n"

#endif
