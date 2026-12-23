#include "sensors.h"

#include <Arduino.h>
#include <math.h>

#include "config_generated.h"
#include "pins.h"

namespace {
constexpr float kPi    = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;
}  // namespace

float Sensors::wrapAngle(float rad) {
    float w = fmodf(rad + kPi, kTwoPi);
    if (w < 0.0f) {
        w += kTwoPi;
    }
    return w - kPi;
}

void Sensors::begin() {
#if HAS_LIMIT_SWITCHES
    // Configure limit switches (GPIO 34/35/36/39 are input-only with no internal pull-ups)
    auto configureLimitPin = [](int pin) {
        if (pin < 0) {
            return;
        }
        if (pin >= 34) {
            pinMode(pin, INPUT);
        } else {
            pinMode(pin, hw::LIMIT_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN);
        }
    };
    configureLimitPin(hw::PIN_LIMIT_LEFT);
    configureLimitPin(hw::PIN_LIMIT_RIGHT);
#endif

    // Hardware PCNT 4x full quadrature with maximum hardware glitch filter (1023 APB ticks ~12.8 us)
    ESP32Encoder::useInternalWeakPullResistors = puType::none;

    cart_enc_.attachFullQuad(hw::PIN_CART_ENC_A, hw::PIN_CART_ENC_B);
    cart_enc_.setFilter(1023);
    cart_enc_.clearCount();

    pole_enc_.attachFullQuad(hw::PIN_POLE_ENC_A, hw::PIN_POLE_ENC_B);
    pole_enc_.setFilter(1023);
    pole_enc_.clearCount();

    pole_offset_rad_ = 0.0f;
    resetVelocityFilter();
}

float Sensors::readCartPosMeters(int64_t& raw_counts) const {
    raw_counts = cart_enc_.getCount();
    return hw::CART_ENC_SIGN * (static_cast<float>(raw_counts) / hw::CART_COUNTS_PER_M);
}

float Sensors::readPoleAngleRad(int64_t& raw_counts) const {
    raw_counts = pole_enc_.getCount();
    const float raw_rad = hw::POLE_ENC_SIGN * (static_cast<float>(raw_counts) / hw::POLE_COUNTS_PER_RAD);
    return wrapAngle(raw_rad + pole_offset_rad_);
}

bool Sensors::readLimitSwitch(int pin) {
#if HAS_LIMIT_SWITCHES
    if (pin < 0) {
        return false;
    }
    const int level = digitalRead(pin);
    return hw::LIMIT_ACTIVE_LOW ? (level == LOW) : (level == HIGH);
#else
    (void)pin;
    return false;
#endif
}

void Sensors::zeroUpright() {
    cart_enc_.clearCount();
    pole_enc_.clearCount();
    pole_offset_rad_ = 0.0f;
    resetVelocityFilter();
}

void Sensors::zeroDownward() {
    cart_enc_.clearCount();
    pole_enc_.clearCount();
    pole_offset_rad_ = kPi;
    resetVelocityFilter();
}

void Sensors::resetVelocityFilter() {
    int64_t c_cnt = 0;
    int64_t p_cnt = 0;
    x_prev_        = readCartPosMeters(c_cnt);
    theta_prev_    = readPoleAngleRad(p_cnt);
    xd_filt_       = 0.0f;
    thetad_filt_   = 0.0f;
    filter_primed_ = true;
}

void Sensors::update(SensorReading& out) {
    out.x     = readCartPosMeters(out.cart_counts);
    out.theta = readPoleAngleRad(out.pole_counts);
    out.lim_l = readLimitSwitch(hw::PIN_LIMIT_LEFT);
    out.lim_r = readLimitSwitch(hw::PIN_LIMIT_RIGHT);

    if (!filter_primed_) {
        x_prev_        = out.x;
        theta_prev_    = out.theta;
        xd_filt_       = 0.0f;
        thetad_filt_   = 0.0f;
        filter_primed_ = true;
    } else {
        const float raw_xd = (out.x - x_prev_) / cfg::TS_SEC;
        const float raw_th = wrapAngle(out.theta - theta_prev_) / cfg::TS_SEC;

        xd_filt_     = cfg::FILT_ALPHA * raw_xd + (1.0f - cfg::FILT_ALPHA) * xd_filt_;
        thetad_filt_ = cfg::FILT_ALPHA * raw_th + (1.0f - cfg::FILT_ALPHA) * thetad_filt_;

        x_prev_     = out.x;
        theta_prev_ = out.theta;
    }

    out.xd     = xd_filt_;
    out.thetad = thetad_filt_;
}
