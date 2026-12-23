#include "actuator.h"

#include <Arduino.h>
#include <math.h>

#include "config_generated.h"
#include "pins.h"

namespace {
constexpr float kIdleDeadbandVolts = 0.08f;
constexpr float kDeadzoneKneeVolts = 1.5f;
}  // namespace

void Actuator::begin() {
    max_duty_ = (1UL << hw::PWM_RES_BITS) - 1UL;

    pinMode(hw::PIN_MOTOR_IN1, OUTPUT);
    pinMode(hw::PIN_MOTOR_IN2, OUTPUT);
    digitalWrite(hw::PIN_MOTOR_IN1, LOW);
    digitalWrite(hw::PIN_MOTOR_IN2, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(hw::PIN_MOTOR_ENA, hw::PWM_FREQ_HZ, hw::PWM_RES_BITS);
#else
    ledcSetup(hw::PWM_LEDC_CHANNEL, hw::PWM_FREQ_HZ, hw::PWM_RES_BITS);
    ledcAttachPin(hw::PIN_MOTOR_ENA, hw::PWM_LEDC_CHANNEL);
#endif

    stop();
}

void Actuator::writeDuty(uint32_t duty) {
    if (duty > max_duty_) {
        duty = max_duty_;
    }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(hw::PIN_MOTOR_ENA, duty);
#else
    ledcWrite(hw::PWM_LEDC_CHANNEL, duty);
#endif
}

void Actuator::stop() {
    writeDuty(0);
    digitalWrite(hw::PIN_MOTOR_IN1, LOW);
    digitalWrite(hw::PIN_MOTOR_IN2, LOW);
}

float Actuator::writeVoltage(float u_cmd) {
    // Reject NaN/Inf safely
    if (!isfinite(u_cmd)) {
        stop();
        return 0.0f;
    }

    // Strict clamping to [-V_MAX, +V_MAX]
    float u_sat = u_cmd;
    if (u_sat > cfg::V_MAX) {
        u_sat = cfg::V_MAX;
    } else if (u_sat < -cfg::V_MAX) {
        u_sat = -cfg::V_MAX;
    }

    const float mag = fabsf(u_sat);
    if (mag < kIdleDeadbandVolts) {
        stop();
        return 0.0f;
    }

    // Direction pins incorporating MOTOR_DIR_SIGN
    const bool dir_pos = (u_sat * static_cast<float>(hw::MOTOR_DIR_SIGN)) > 0.0f;
    if (dir_pos) {
        digitalWrite(hw::PIN_MOTOR_IN1, HIGH);
        digitalWrite(hw::PIN_MOTOR_IN2, LOW);
    } else {
        digitalWrite(hw::PIN_MOTOR_IN1, LOW);
        digitalWrite(hw::PIN_MOTOR_IN2, HIGH);
    }

    // Continuous piecewise-linear soft deadzone ramp:
    //   |u_sat| <= kDeadzoneKneeVolts : 0 -> PWM_DEADZONE_DUTY
    //   |u_sat| >  kDeadzoneKneeVolts : PWM_DEADZONE_DUTY -> max_duty_ (1023)
    uint32_t duty = 0;
    if (hw::PWM_DEADZONE_DUTY > 0 && hw::PWM_DEADZONE_DUTY < max_duty_ && cfg::V_MAX > kDeadzoneKneeVolts) {
        if (mag <= kDeadzoneKneeVolts) {
            const float ramp = (mag / kDeadzoneKneeVolts) * static_cast<float>(hw::PWM_DEADZONE_DUTY);
            duty = static_cast<uint32_t>(lroundf(ramp));
        } else {
            const float frac = (mag - kDeadzoneKneeVolts) / (cfg::V_MAX - kDeadzoneKneeVolts);
            const float span = static_cast<float>(max_duty_ - hw::PWM_DEADZONE_DUTY);
            duty = static_cast<uint32_t>(lroundf(static_cast<float>(hw::PWM_DEADZONE_DUTY) + frac * span));
        }
    } else {
        const float frac = mag / cfg::V_MAX;
        duty = static_cast<uint32_t>(lroundf(frac * static_cast<float>(max_duty_)));
    }
    if (duty > max_duty_) {
        duty = max_duty_;
    }

    writeDuty(duty);
    return u_sat;
}
