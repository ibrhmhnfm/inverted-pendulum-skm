#pragma once

#include <stdint.h>
#include <ESP32Encoder.h>

struct SensorReading {
    int64_t cart_counts = 0;
    int64_t pole_counts = 0;
    float   x           = 0.0f;  // [m]
    float   xd          = 0.0f;  // [m/s] filtered finite-difference
    float   theta       = 0.0f;  // [rad] wrapped to [-pi, pi], 0 = upright
    float   thetad      = 0.0f;  // [rad/s] filtered finite-difference
    bool    lim_l       = false; // true when left limit switch is triggered
    bool    lim_r       = false; // true when right limit switch is triggered
};

class Sensors {
public:
    void begin();

    // Sample hardware PCNT encoders, limit switches, and update filtered derivatives.
    void update(SensorReading& out);

    // Zero cart at center (x = 0) and pole upright (theta = 0).
    void zeroUpright();

    // Zero cart at center (x = 0) and pole hanging straight down (theta = pi rad).
    void zeroDownward();

    // Reset LPF finite-difference filter states to current position (prevents startup kick).
    void resetVelocityFilter();

    // Wrap angle in radians to [-pi, pi].
    static float wrapAngle(float rad);

private:
    float readCartPosMeters(int64_t& raw_counts) const;
    float readPoleAngleRad(int64_t& raw_counts) const;
    static bool readLimitSwitch(int pin);

    mutable ESP32Encoder cart_enc_;
    mutable ESP32Encoder pole_enc_;

    float pole_offset_rad_ = 0.0f;
    float x_prev_          = 0.0f;
    float theta_prev_      = 0.0f;
    float xd_filt_         = 0.0f;
    float thetad_filt_     = 0.0f;
    bool  filter_primed_   = false;
};
