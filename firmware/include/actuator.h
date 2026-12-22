#pragma once

#include <stdint.h>

class Actuator {
public:
    void begin();

    // Clamp u_cmd to [-V_MAX, +V_MAX], apply direction & PWM, and return clamped u_sat.
    float writeVoltage(float u_cmd);

    // Immediate safe motor stop: ENA = 0, IN1 = LOW, IN2 = LOW.
    void stop();

private:
    void writeDuty(uint32_t duty);
    uint32_t max_duty_ = 1023;
};
