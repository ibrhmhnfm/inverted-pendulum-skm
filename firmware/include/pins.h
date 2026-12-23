#pragma once
// ============================================================================
// Hardware Pinout, Encoder Calibration & PWM Configuration (Rig #2)
//
// IMPORTANT:
//   - This header MUST remain completely independent of config_generated.h
//     (do NOT include config_generated.h or reference V_MAX here).
//   - Motor and encoder GPIOs below are lab-verified on Rig #2.
//   - Sign multipliers, encoder CPR scales, and PWM deadzone compensation are
//     centralized below for trivial one-line edits after bench calibration.
//
// ESP32 GPIO Safety Reminders:
//   - AVOID GPIO 6-11 (connected to internal SPI flash).
//   - AVOID GPIO 1, 3 (UART0 TX/RX used by USB serial telemetry).
//   - AVOID strapping pins GPIO 0, 2, 12, 15.
//   - NOTE: GPIO 34, 35, 36, 39 are INPUT-ONLY and have NO internal pull-ups.
// ============================================================================

#include <stdint.h>

#define PINS_VERIFIED 1
#define HAS_LIMIT_SWITCHES 0

#if PINS_VERIFIED == 0
#warning "PINS_VERIFIED is 0: Placeholder TBD GPIOs and encoder CPRs are active. Verify hardware wiring (docs/hardware_checklist.md) before energizing motor!"
#endif

namespace hw {

// ----------------------------------------------------------------------------
// L298N H-Bridge Motor Driver Pins (Lab-verified on Rig #2)
// ----------------------------------------------------------------------------
constexpr int PIN_MOTOR_ENA = 25;  // PWM speed input (L298N ENA)
constexpr int PIN_MOTOR_IN1 = 26;  // Direction input 1 (L298N IN1)
constexpr int PIN_MOTOR_IN2 = 27;  // Direction input 2 (L298N IN2)

// ----------------------------------------------------------------------------
// Quadrature Encoder Pins (Lab-verified on Rig #2)
// ----------------------------------------------------------------------------
constexpr int PIN_CART_ENC_A = 18;  // Cart encoder channel A
constexpr int PIN_CART_ENC_B = 32;  // Cart encoder channel B
constexpr int PIN_POLE_ENC_A = 19;  // Pole encoder channel A
constexpr int PIN_POLE_ENC_B = 33;  // Pole encoder channel B

// ----------------------------------------------------------------------------
// Track Limit Switch Pins (Disabled: HAS_LIMIT_SWITCHES == 0, -1 pin guards)
// Software +/-X_LIM protection remains active in the main control loop.
// ----------------------------------------------------------------------------
constexpr int  PIN_LIMIT_LEFT   = -1;    // Disabled (no physical switches wired)
constexpr int  PIN_LIMIT_RIGHT  = -1;    // Disabled (no physical switches wired)
constexpr bool LIMIT_ACTIVE_LOW = true;  // Used only when HAS_LIMIT_SWITCHES == 1

// ----------------------------------------------------------------------------
// Encoder Calibration & Polarity Signs (Lab-verified on Rig #2 in BENCH mode)
// Conventions:
//   +x     : cart moving RIGHT
//   +theta : pole rotating CLOCKWISE from upright vertical (0 rad = upright)
//   +u     : pushes cart RIGHT (x_ddot > 0, theta_ddot < 0 at theta = 0)
// ----------------------------------------------------------------------------
constexpr float CART_COUNTS_PER_M   = 24440.0f;    // Lab-verified: avg 4888 counts over 0.20 m (4x quad)
constexpr float POLE_COUNTS_PER_RAD = 636.61977f;  // Lab-verified: 4000 CPR / (2*pi) (4x quad)

constexpr float CART_ENC_SIGN  = -1.0f;  // Lab-verified: sliding right counted negative -> invert
constexpr float POLE_ENC_SIGN  = 1.0f;   // Lab-verified: CCW counted negative -> CW (+theta) is positive
constexpr int   MOTOR_DIR_SIGN = -1;     // Lab-verified: positive m1 voltage moved cart left -> invert

// ----------------------------------------------------------------------------
// L298N PWM Configuration (1 kHz reduces BJT switching/coast-decay loss at low duty)
// ----------------------------------------------------------------------------
constexpr uint32_t PWM_FREQ_HZ       = 1000;  // [Hz] BJT-friendly PWM frequency for L298N
constexpr uint8_t  PWM_RES_BITS      = 10;    // [bits] 10-bit resolution (0..1023)
constexpr uint8_t  PWM_LEDC_CHANNEL  = 0;     // LEDC channel (used on Arduino-ESP32 < 3.0)
constexpr uint16_t PWM_DEADZONE_DUTY = 620;   // Lab-tuned (m2_softdz): soft deadzone knee duty at kDeadzoneKneeVolts (1.0 V)

}  // namespace hw
