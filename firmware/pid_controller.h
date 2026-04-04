// pid_controller.h
// PID controller for Eagle-1. used for both rate (inner) and angle (outer) loops.
//
// features:
//   - derivative on measurement (not error) — avoids kick on setpoint changes
//   - first-order LPF on D term
//   - anti-windup clamp on I term

#ifndef EAGLE1_PID_CONTROLLER_H
#define EAGLE1_PID_CONTROLLER_H

#include <stdint.h>
#include "config.h"


class PIDController {
public:
    PIDController(float kp, float ki, float kd,
                  float d_lpf_hz   = DTERM_LPF_HZ,
                  float output_max = PID_OUTPUT_MAX,
                  float iterm_max  = PID_ITERM_MAX);

    void  reset();
    float compute(float setpoint, float measured, float dt);

    // runtime gain adjustment (used by MSP tuning)
    void setKp(float kp) { _kp = kp; }
    void setKi(float ki) { _ki = ki; }
    void setKd(float kd) { _kd = kd; }
    void setOutputMax(float m) { _output_max = m; }
    void setItermMax(float m)  { _iterm_max  = m; }

    // for blackbox / telemetry
    float getP()      const { return _last_p; }
    float getI()      const { return _last_i; }
    float getD()      const { return _last_d; }
    float getOutput() const { return _last_output; }
    float getKp()     const { return _kp; }
    float getKi()     const { return _ki; }
    float getKd()     const { return _kd; }

private:
    float _kp, _ki, _kd;
    float _output_max;
    float _iterm_max;

    float _integral;
    float _prev_measurement;
    float _d_filtered;
    bool  _first_run;

    float _d_lpf_alpha;
    float _d_lpf_hz;

    float _last_p, _last_i, _last_d, _last_output;

    static float _calcAlpha(float cutoff_hz, float dt);
    static float _clamp(float val, float limit);
};


// Convenience wrapper for all 3 axes + cascaded angle loop
class FlightPID {
public:
    FlightPID();

    // compute all axes. angle_mode=true enables outer angle loop.
    // in angle mode the roll/pitch setpoints from RC are angle targets (deg),
    // not rate targets. outer loop outputs rate setpoint for inner loop.
    void compute(
        float roll_setpoint_dps,  float pitch_setpoint_dps,  float yaw_setpoint_dps,
        float roll_rate_dps,      float pitch_rate_dps,       float yaw_rate_dps,
        float roll_angle_deg,     float pitch_angle_deg,
        float roll_angle_sp,      float pitch_angle_sp,
        bool  angle_mode,
        float dt
    );

    void resetAll();

    float getRollOutput()  const { return _roll_output;  }
    float getPitchOutput() const { return _pitch_output; }
    float getYawOutput()   const { return _yaw_output;   }

    // public so main loop can read individual P/I/D terms for blackbox
    PIDController rollRate;
    PIDController pitchRate;
    PIDController yawRate;
    PIDController rollAngle;
    PIDController pitchAngle;

private:
    float _roll_output, _pitch_output, _yaw_output;
};

#endif
