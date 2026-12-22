#pragma once
// ============================================================================
// Hardware Pinout, Encoder Calibration & PWM Configuration (Rig #2)
//
// IMPORTANT:
//   - This header MUST remain completely independent of config_generated.h
//     (do NOT include config_generated.h or reference V_MAX here).
//   - All GPIO assignments and calibration constants below are pre-lab
//     placeholders marked TBD. Verify against the physical red carrier PCB
//     (see docs/hardware_checklist.md) and set PINS_VERIFIED to 1 before
//     energizing the motor.
//
// ESP32 GPIO Safety Reminders:
//   - AVOID GPIO 6-11 (connected to internal SPI flash).
//   - AVOID GPIO 1, 3 (UART0 TX/RX used by USB serial telemetry).
//   - AVOID strapping pins GPIO 0, 2, 12, 15.
//   - NOTE: GPIO 34, 35, 36, 39 are INPUT-ONLY and have NO internal pull-ups
//     (external pull-up/pull-down resistors on the carrier PCB are required).
// ============================================================================

#include <stdint.h>

#define PINS_VERIFIED 0

#if PINS_VERIFIED == 0
#warning "PINS_VERIFIED is 0: Placeholder TBD GPIOs and encoder CPRs are active. Verify hardware wiring (docs/hardware_checklist.md) before energizing motor!"
#endif

namespace hw {

// ----------------------------------------------------------------------------
// L298N H-Bridge Motor Driver Pins (TBD: trace on custom red carrier PCB)
// ----------------------------------------------------------------------------
constexpr int PIN_MOTOR_ENA = 25;  // TBD: PWM speed input (L298N ENA)
constexpr int PIN_MOTOR_IN1 = 26;  // TBD: Direction input 1 (L298N IN1)
constexpr int PIN_MOTOR_IN2 = 27;  // TBD: Direction input 2 (L298N IN2)

// ----------------------------------------------------------------------------
// Quadrature Encoder Pins (TBD: verify 3.3V levels after DIP level-shifters)
// ----------------------------------------------------------------------------
constexpr int PIN_CART_ENC_A = 32;  // TBD: Cart encoder channel A
constexpr int PIN_CART_ENC_B = 33;  // TBD: Cart encoder channel B
constexpr int PIN_POLE_ENC_A = 18;  // TBD: Pole encoder channel A
constexpr int PIN_POLE_ENC_B = 19;  // TBD: Pole encoder channel B

// ----------------------------------------------------------------------------
// Track Limit Switch Pins (TBD: verify active level & external pull-ups)
// Note: GPIO 34 and 35 are input-only with no internal pull-up resistors.
// ----------------------------------------------------------------------------
constexpr int PIN_LIMIT_LEFT  = 34;  // TBD: Left rail limit switch
constexpr int PIN_LIMIT_RIGHT = 35;  // TBD: Right rail limit switch
constexpr bool LIMIT_ACTIVE_LOW = true;  // TBD: true if switch pulls pin LOW when pressed

// ----------------------------------------------------------------------------
// Encoder Calibration & Polarity Signs (TBD: measure in BENCH mode `m4`)
// Conventions:
//   +x     : cart moving RIGHT
//   +theta : pole rotating CLOCKWISE from upright vertical (0 rad = upright)
//   +u     : pushes cart RIGHT (x_ddot > 0, theta_ddot < 0 at theta = 0)
// ----------------------------------------------------------------------------
constexpr float CART_COUNTS_PER_M   = 14550.0f;    // TBD: counts per meter (4x quadrature)
constexpr float POLE_COUNTS_PER_RAD = 381.97186f;  // TBD: 2400 CPR / (2*pi) (4x quadrature)

constexpr float CART_ENC_SIGN  = 1.0f;  // TBD: +1.0f or -1.0f
constexpr float POLE_ENC_SIGN  = 1.0f;  // TBD: +1.0f or -1.0f
constexpr int   MOTOR_DIR_SIGN = 1;     // TBD: +1 or -1

// ----------------------------------------------------------------------------
// L298N PWM Configuration (2-5 kHz recommended for L298N BJT driver; NOT 20 kHz)
// ----------------------------------------------------------------------------
constexpr uint32_t PWM_FREQ_HZ       = 2500;  // [Hz] BJT-safe PWM frequency for L298N
constexpr uint8_t  PWM_RES_BITS      = 10;    // [bits] 10-bit resolution (0..1023)
constexpr uint8_t  PWM_LEDC_CHANNEL  = 0;     // LEDC channel (used on Arduino-ESP32 < 3.0)
constexpr uint16_t PWM_DEADZONE_DUTY = 0;     // TBD: [0..1023] deadzone compensation (0 = disabled)

}  // namespace hw
