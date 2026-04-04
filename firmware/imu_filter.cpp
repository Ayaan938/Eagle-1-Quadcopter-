// imu_filter.cpp
// Mahony AHRS + MPU-6050 driver for Eagle-1

#include "imu_filter.h"
#include <Wire.h>
#include <math.h>
#include <string.h>

// MPU-6050 register addresses
// full map: https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf
#define MPU6050_ADDR                0x68
#define MPU6050_REG_SMPLRT_DIV     0x19
#define MPU6050_REG_CONFIG         0x1A
#define MPU6050_REG_GYRO_CONFIG    0x1B
#define MPU6050_REG_ACCEL_CONFIG   0x1C
#define MPU6050_REG_INT_PIN_CFG    0x37
#define MPU6050_REG_INT_ENABLE     0x38
#define MPU6050_REG_ACCEL_XOUT_H  0x3B
#define MPU6050_REG_TEMP_OUT_H     0x41
#define MPU6050_REG_GYRO_XOUT_H   0x43
#define MPU6050_REG_PWR_MGMT_1    0x6B
#define MPU6050_REG_WHO_AM_I      0x75

// gyro FS = ±2000°/s -> 16.4 LSB per deg/s
#define MPU6050_GYRO_FS_2000    0x18
#define MPU6050_GYRO_SENS       16.4f

// accel FS = ±8g -> 4096 LSB/g
#define MPU6050_ACCEL_FS_8G     0x10
#define MPU6050_ACCEL_SENS      4096.0f
#define GRAVITY_MS2             9.80665f

// DLPF: 0x02 = 98Hz bandwidth. tried 42Hz initially, too much lag.
#define MPU6050_DLPF_BW98       0x02


ImuFilter::ImuFilter(float kp, float ki)
    : _kp(kp), _ki(ki), _healthy(false), _temp_celsius(0.0f)
{
    _state.q           = {1.0f, 0.0f, 0.0f, 0.0f};
    _state.angles      = {0.0f, 0.0f, 0.0f};
    _state.integrator[0] = _state.integrator[1] = _state.integrator[2] = 0.0f;
    _state.initialised = false;

    memset(_gyro_offset,  0, sizeof(_gyro_offset));
    memset(_accel_offset, 0, sizeof(_accel_offset));

    _gx_cal = _gy_cal = _gz_cal = 0.0f;

    _gyro_scale  = (1.0f / MPU6050_GYRO_SENS)  * DEG_TO_RAD;
    _accel_scale = (1.0f / MPU6050_ACCEL_SENS)  * GRAVITY_MS2;
}


bool ImuFilter::begin()
{
    Wire.begin();
    Wire.setClock(400000);  // 400kHz fast mode

    delay(100);

    uint8_t who = _readRegister(MPU6050_REG_WHO_AM_I);
    if (who != 0x68 && who != 0x72) {
        // 0x68 = MPU-6050, 0x72 = MPU-6000 (compatible)
        // if you're getting 0x00 here, check your I2C pullups
        return false;
    }

    // wake from sleep
    _writeRegister(MPU6050_REG_PWR_MGMT_1, 0x00);
    delay(10);

    // use gyro X PLL as clock — more stable than internal oscillator
    _writeRegister(MPU6050_REG_PWR_MGMT_1, 0x01);
    delay(10);

    _writeRegister(MPU6050_REG_CONFIG,       MPU6050_DLPF_BW98);
    _writeRegister(MPU6050_REG_SMPLRT_DIV,   0x00);  // 1kHz output rate
    _writeRegister(MPU6050_REG_GYRO_CONFIG,  MPU6050_GYRO_FS_2000);
    _writeRegister(MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_FS_8G);

    // data-ready interrupt, active high, clear on any read
    _writeRegister(MPU6050_REG_INT_PIN_CFG, 0x02);
    _writeRegister(MPU6050_REG_INT_ENABLE,  0x01);

    _healthy = true;
    return true;
}


bool ImuFilter::readRaw(ImuRawData_t &raw)
{
    uint8_t buf[14];
    _readRegisters(MPU6050_REG_ACCEL_XOUT_H, 14, buf);

    // big-endian to signed 16-bit
    raw.accel_raw[0] = (int16_t)((buf[0]  << 8) | buf[1]);
    raw.accel_raw[1] = (int16_t)((buf[2]  << 8) | buf[3]);
    raw.accel_raw[2] = (int16_t)((buf[4]  << 8) | buf[5]);
    raw.temp_raw     = (int16_t)((buf[6]  << 8) | buf[7]);
    raw.gyro_raw[0]  = (int16_t)((buf[8]  << 8) | buf[9]);
    raw.gyro_raw[1]  = (int16_t)((buf[10] << 8) | buf[11]);
    raw.gyro_raw[2]  = (int16_t)((buf[12] << 8) | buf[13]);

    return true;
}


void ImuFilter::scaleData(const ImuRawData_t &raw, ImuScaledData_t &scaled)
{
    scaled.accel_ms2[0] = (float)raw.accel_raw[0] * _accel_scale - _accel_offset[0];
    scaled.accel_ms2[1] = (float)raw.accel_raw[1] * _accel_scale - _accel_offset[1];
    scaled.accel_ms2[2] = (float)raw.accel_raw[2] * _accel_scale - _accel_offset[2];

    scaled.gyro_rps[0]  = (float)raw.gyro_raw[0]  * _gyro_scale  - _gyro_offset[0];
    scaled.gyro_rps[1]  = (float)raw.gyro_raw[1]  * _gyro_scale  - _gyro_offset[1];
    scaled.gyro_rps[2]  = (float)raw.gyro_raw[2]  * _gyro_scale  - _gyro_offset[2];

    // datasheet: T[°C] = raw/340 + 36.53
    scaled.temp_celsius = (float)raw.temp_raw / 340.0f + 36.53f;
    _temp_celsius = scaled.temp_celsius;

    _gx_cal = scaled.gyro_rps[0];
    _gy_cal = scaled.gyro_rps[1];
    _gz_cal = scaled.gyro_rps[2];
}


bool ImuFilter::calibrateGyro()
{
    double gx_sum = 0, gy_sum = 0, gz_sum = 0;
    double ax_sum = 0, ay_sum = 0, az_sum = 0;
    ImuRawData_t raw;

    // TODO: would be nice to print progress here but debug uart might not be
    // initialised yet at startup. maybe blink the LED?

    for (int i = 0; i < GYRO_CALIB_SAMPLES; i++) {
        readRaw(raw);
        gx_sum += raw.gyro_raw[0];
        gy_sum += raw.gyro_raw[1];
        gz_sum += raw.gyro_raw[2];
        ax_sum += raw.accel_raw[0];
        ay_sum += raw.accel_raw[1];
        az_sum += raw.accel_raw[2];
        delay(2);
    }

    float gx_off = (float)(gx_sum / GYRO_CALIB_SAMPLES) * _gyro_scale;
    float gy_off = (float)(gy_sum / GYRO_CALIB_SAMPLES) * _gyro_scale;
    float gz_off = (float)(gz_sum / GYRO_CALIB_SAMPLES) * _gyro_scale;

    // sanity check — if bias is > 5°/s the quad was moving. reject.
    if (fabsf(gx_off * RAD_TO_DEG) > GYRO_BIAS_LIMIT_DPS ||
        fabsf(gy_off * RAD_TO_DEG) > GYRO_BIAS_LIMIT_DPS ||
        fabsf(gz_off * RAD_TO_DEG) > GYRO_BIAS_LIMIT_DPS) {
        return false;
    }

    _gyro_offset[0] = gx_off;
    _gyro_offset[1] = gy_off;
    _gyro_offset[2] = gz_off;

    // accel: X and Y should be 0 at rest, Z should be 1g
    _accel_offset[0] = (float)(ax_sum / GYRO_CALIB_SAMPLES) * _accel_scale;
    _accel_offset[1] = (float)(ay_sum / GYRO_CALIB_SAMPLES) * _accel_scale;
    _accel_offset[2] = (float)(az_sum / GYRO_CALIB_SAMPLES) * _accel_scale - GRAVITY_MS2;

    return true;
}


// Mahony AHRS update. call at 1kHz.
// took me an embarrassing amount of time to get the gravity vector direction
// right. the estimated gravity in body frame comes from the third column of
// the rotation matrix, NOT the third row.
void ImuFilter::update(float gx, float gy, float gz,
                        float ax, float ay, float az,
                        float dt)
{
    float q0 = _state.q.w;
    float q1 = _state.q.x;
    float q2 = _state.q.y;
    float q3 = _state.q.z;

    float recipNorm;
    float vx, vy, vz;
    float ex, ey, ez;
    float qa, qb, qc;

    // skip accel correction during free-fall (magnitude near zero)
    // also helps if IMU is saturated during a crash
    float accel_sq = ax*ax + ay*ay + az*az;
    bool use_accel = (accel_sq > 0.01f);

    if (use_accel) {
        recipNorm = 1.0f / sqrtf(accel_sq);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        // estimated gravity direction in body frame from current quaternion
        vx = 2.0f * (q1*q3 - q0*q2);
        vy = 2.0f * (q0*q1 + q2*q3);
        vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

        // cross product error between measured and estimated gravity
        ex = ay*vz - az*vy;
        ey = az*vx - ax*vz;
        ez = ax*vy - ay*vx;

        // integral feedback (Ki) — slowly corrects gyro bias
        if (_ki > 0.0f) {
            _state.integrator[0] += _ki * ex * dt;
            _state.integrator[1] += _ki * ey * dt;
            _state.integrator[2] += _ki * ez * dt;
            gx += _state.integrator[0];
            gy += _state.integrator[1];
            gz += _state.integrator[2];
        }

        // proportional feedback (Kp)
        gx += _kp * ex;
        gy += _kp * ey;
        gz += _kp * ez;
    }

    // integrate quaternion rate: q_dot = 0.5 * q * [0, gx, gy, gz]
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;

    qa = q0; qb = q1; qc = q2;

    q0 += (-qb*gx - qc*gy - q3*gz);
    q1 += ( qa*gx + qc*gz - q3*gy);
    q2 += ( qa*gy - qb*gz + q3*gx);
    q3 += ( qa*gz + qb*gy - qc*gx);

    // renormalise
    recipNorm = 1.0f / sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    _state.q.w = q0 * recipNorm;
    _state.q.x = q1 * recipNorm;
    _state.q.y = q2 * recipNorm;
    _state.q.z = q3 * recipNorm;

    _state.initialised = true;
    _updateEuler();
}


void ImuFilter::getGyroRates(float &gx, float &gy, float &gz) const {
    gx = _gx_cal;
    gy = _gy_cal;
    gz = _gz_cal;
}


void ImuFilter::_updateEuler()
{
    float q0 = _state.q.w;
    float q1 = _state.q.x;
    float q2 = _state.q.y;
    float q3 = _state.q.z;

    _state.angles.roll  = RAD_TO_DEG * atan2f(2.0f*(q0*q1 + q2*q3),
                                               1.0f - 2.0f*(q1*q1 + q2*q2));

    float sinp = 2.0f * (q0*q2 - q3*q1);
    if (fabsf(sinp) >= 1.0f)
        _state.angles.pitch = RAD_TO_DEG * copysignf(M_PI / 2.0f, sinp);
    else
        _state.angles.pitch = RAD_TO_DEG * asinf(sinp);

    _state.angles.yaw   = RAD_TO_DEG * atan2f(2.0f*(q0*q3 + q1*q2),
                                               1.0f - 2.0f*(q2*q2 + q3*q3));
}


// I2C helpers

void ImuFilter::_writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

uint8_t ImuFilter::_readRegister(uint8_t reg) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0x00;
}

void ImuFilter::_readRegisters(uint8_t reg, uint8_t count, uint8_t *buf) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU6050_ADDR, count);
    for (uint8_t i = 0; i < count; i++)
        buf[i] = Wire.available() ? Wire.read() : 0x00;
}
