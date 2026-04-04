// imu_filter.h
// Mahony AHRS for Eagle-1. wraps MPU-6050 I2C reads + quaternion filter.
//
// reference: Mahony et al. 2008, "Nonlinear Complementary Filters on the
// Special Orthogonal Group" — the actual paper is dense but the algorithm
// is surprisingly simple once you work through it.
//
// quaternion convention: Hamilton (w + xi + yj + zk)
// body frame: X=forward Y=right Z=up

#ifndef EAGLE1_IMU_FILTER_H
#define EAGLE1_IMU_FILTER_H

#include <stdint.h>
#include "config.h"

#define DEG_TO_RAD  0.017453292519943f
#define RAD_TO_DEG  57.29577951308232f

// raw sample from MPU-6050
typedef struct {
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t temp_raw;
} ImuRawData_t;

// scaled to SI units
typedef struct {
    float accel_ms2[3];     // m/s²
    float gyro_rps[3];      // rad/s
    float temp_celsius;
} ImuScaledData_t;

typedef struct {
    float w, x, y, z;
} Quaternion_t;

typedef struct {
    float roll;     // deg
    float pitch;    // deg
    float yaw;      // deg — drifts without magnetometer, but good enough for
                    // short flights
} EulerAngles_t;

// internal filter state
typedef struct {
    Quaternion_t    q;
    EulerAngles_t   angles;
    float           gyro_bias[3];   // not actually used yet — see TODO in .cpp
    float           integrator[3];  // Ki accumulated error
    bool            initialised;
} MahonyState_t;


class ImuFilter {
public:
    ImuFilter(float kp = MAHONY_KP, float ki = MAHONY_KI);

    // init I2C and configure MPU-6050. returns false if chip not found.
    bool begin();

    // read 14 bytes from MPU-6050 (accel + temp + gyro)
    bool readRaw(ImuRawData_t &raw);

    // convert raw ADC counts to SI units, apply calibration offsets
    void scaleData(const ImuRawData_t &raw, ImuScaledData_t &scaled);

    // static calibration — quad must be completely still.
    // blocks for about 500ms. call once on boot before arming.
    // returns false if IMU was moving during calibration (bias too large)
    bool calibrateGyro();

    // one step of mahony filter. call at IMU_RATE_HZ.
    // gx/gy/gz in rad/s, ax/ay/az in any units (normalised internally)
    void update(float gx, float gy, float gz,
                float ax, float ay, float az,
                float dt);

    const EulerAngles_t& getAngles()     const { return _state.angles; }
    const Quaternion_t&  getQuaternion() const { return _state.q; }

    void getGyroRates(float &gx, float &gy, float &gz) const;

    bool isHealthy() const { return _healthy; }
    float getTemperatureCelsius() const { return _temp_celsius; }

private:
    float _kp, _ki;
    MahonyState_t _state;

    float _gyro_offset[3];
    float _accel_offset[3];

    float _gx_cal, _gy_cal, _gz_cal;

    bool  _healthy;
    float _temp_celsius;

    float _accel_scale;
    float _gyro_scale;

    void    _writeRegister(uint8_t reg, uint8_t value);
    uint8_t _readRegister(uint8_t reg);
    void    _readRegisters(uint8_t reg, uint8_t count, uint8_t *buf);
    void    _updateEuler();
};

#endif
