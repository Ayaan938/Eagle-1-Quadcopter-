// pid_controller.cpp

#include "pid_controller.h"
#include <math.h>


PIDController::PIDController(float kp, float ki, float kd,
                             float d_lpf_hz, float output_max, float iterm_max)
    : _kp(kp), _ki(ki), _kd(kd),
      _output_max(output_max), _iterm_max(iterm_max),
      _integral(0.0f), _prev_measurement(0.0f),
      _d_filtered(0.0f), _first_run(true),
      _d_lpf_hz(d_lpf_hz),
      _last_p(0.0f), _last_i(0.0f), _last_d(0.0f), _last_output(0.0f)
{
    _d_lpf_alpha = _calcAlpha(d_lpf_hz, 1.0f / PID_RATE_HZ);
}


void PIDController::reset() {
    _integral         = 0.0f;
    _prev_measurement = 0.0f;
    _d_filtered       = 0.0f;
    _first_run        = true;
    _last_p = _last_i = _last_d = _last_output = 0.0f;
}


float PIDController::compute(float setpoint, float measured, float dt)
{
    // recalc alpha each time in case dt varies
    _d_lpf_alpha = _calcAlpha(_d_lpf_hz, dt);

    float error = setpoint - measured;

    // P
    float P = _kp * error;

    // I — clamp to prevent windup
    // the clamp is symmetric, so windup in one direction can still unwind
    // if error reverses. this is intentional — see betaflight anti-windup discussion:
    // https://github.com/betaflight/betaflight/issues/7304
    _integral += _ki * error * dt;
    _integral  = _clamp(_integral, _iterm_max);
    float I    = _integral;

    // D — on measurement, not error. avoids derivative kick when setpoint changes.
    // first run: skip D so we don't get a massive spike from uninitialised _prev_measurement
    float D = 0.0f;
    if (!_first_run && _kd != 0.0f) {
        float d_raw = -(measured - _prev_measurement) / dt;
        _d_filtered  = _d_lpf_alpha * d_raw + (1.0f - _d_lpf_alpha) * _d_filtered;
        D = _kd * _d_filtered;
    }

    _prev_measurement = measured;
    _first_run = false;

    float output = _clamp(P + I + D, _output_max);

    _last_p = P;
    _last_i = I;
    _last_d = D;
    _last_output = output;

    return output;
}


float PIDController::_calcAlpha(float cutoff_hz, float dt) {
    if (cutoff_hz <= 0.0f) return 1.0f;
    float tau = 1.0f / (2.0f * M_PI * cutoff_hz);
    return dt / (tau + dt);
}

float PIDController::_clamp(float val, float limit) {
    if (val >  limit) return  limit;
    if (val < -limit) return -limit;
    return val;
}


// -------------------------------------------------------------------

FlightPID::FlightPID()
    : rollRate  (PID_ROLL_KP,        PID_ROLL_KI,        PID_ROLL_KD,        DTERM_LPF_HZ),
      pitchRate (PID_PITCH_KP,       PID_PITCH_KI,       PID_PITCH_KD,       DTERM_LPF_HZ),
      yawRate   (PID_YAW_KP,         PID_YAW_KI,         PID_YAW_KD,         0.0f),
      rollAngle (PID_ANGLE_ROLL_KP,  0.0f,               0.0f,               0.0f),
      pitchAngle(PID_ANGLE_PITCH_KP, 0.0f,               0.0f,               0.0f),
      _roll_output(0.0f), _pitch_output(0.0f), _yaw_output(0.0f)
{
}


void FlightPID::resetAll() {
    rollRate.reset();
    pitchRate.reset();
    yawRate.reset();
    rollAngle.reset();
    pitchAngle.reset();
    _roll_output = _pitch_output = _yaw_output = 0.0f;
}


void FlightPID::compute(
    float roll_setpoint_dps,  float pitch_setpoint_dps,  float yaw_setpoint_dps,
    float roll_rate_dps,      float pitch_rate_dps,       float yaw_rate_dps,
    float roll_angle_deg,     float pitch_angle_deg,
    float roll_angle_sp,      float pitch_angle_sp,
    bool  angle_mode,
    float dt)
{
    float final_roll_sp  = roll_setpoint_dps;
    float final_pitch_sp = pitch_setpoint_dps;

    if (angle_mode) {
        // outer loop: angle error -> rate setpoint
        // clamp angle error so we don't command crazy rates if we're very far off level
        float roll_err  = roll_angle_sp  - roll_angle_deg;
        float pitch_err = pitch_angle_sp - pitch_angle_deg;

        roll_err  = _clamp_angle(roll_err,  MAX_ANGLE_DEG);
        pitch_err = _clamp_angle(pitch_err, MAX_ANGLE_DEG);

        // outer P-only — output is in deg/s
        float roll_rate_cmd  = rollAngle.compute(roll_angle_sp,  roll_angle_deg,  dt);
        float pitch_rate_cmd = pitchAngle.compute(pitch_angle_sp, pitch_angle_deg, dt);

        // clamp output rate to physical limits
        if (roll_rate_cmd  >  MAX_ROLL_RATE_DPS)  roll_rate_cmd  =  MAX_ROLL_RATE_DPS;
        if (roll_rate_cmd  < -MAX_ROLL_RATE_DPS)  roll_rate_cmd  = -MAX_ROLL_RATE_DPS;
        if (pitch_rate_cmd >  MAX_PITCH_RATE_DPS) pitch_rate_cmd =  MAX_PITCH_RATE_DPS;
        if (pitch_rate_cmd < -MAX_PITCH_RATE_DPS) pitch_rate_cmd = -MAX_PITCH_RATE_DPS;

        final_roll_sp  = roll_rate_cmd;
        final_pitch_sp = pitch_rate_cmd;

        // FIXME: horizon mode blending should happen before compute() is called,
        // but right now caller is passing pre-blended setpoints. works for now
        // but means this code path always treats it as pure angle mode.
        // revisit when properly implementing horizon mode blend curve.
    }

    _roll_output  = rollRate.compute( final_roll_sp,  roll_rate_dps,  dt);
    _pitch_output = pitchRate.compute(final_pitch_sp, pitch_rate_dps, dt);
    _yaw_output   = yawRate.compute(  yaw_setpoint_dps, yaw_rate_dps, dt);
}

// local helper — not exposed in header
float FlightPID::_clamp_angle(float val, float limit) {
    if (val >  limit) return  limit;
    if (val < -limit) return -limit;
    return val;
}
