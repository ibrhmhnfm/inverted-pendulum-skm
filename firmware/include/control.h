#pragma once

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "actuator.h"
#include "sensors.h"
#include "telemetry.h"

enum class ControlMode : uint8_t {
    IDLE             = 0,
    OPEN_LOOP        = 1,
    CLOSED_LOOP_CTRL = 2,
    CLOSED_LOOP_OBS  = 3,
    BENCH            = 4,
    FAULT            = 5,
};

enum class ObserverType : uint8_t {
    LUENBERGER = 0,  // Default: L_LUEN
    KALMAN     = 1,  // Drop-in steady-state Kalman: L_KALMAN
};

enum class FaultReason : uint8_t {
    NONE       = 0,
    LIMIT_SW   = 1,
    CART_XLIM  = 2,
    POLE_ANGLE = 3,
};

enum class CommandId : uint8_t {
    NONE = 0,
    SET_IDLE,
    SET_OPEN_LOOP,
    SET_CLOSED_LOOP_CTRL,
    SET_CLOSED_LOOP_OBS,
    SET_BENCH,
    BENCH_JOG,
    SET_OBSERVER_LUEN,
    SET_OBSERVER_KALMAN,
    ZERO_UPRIGHT,
    ZERO_DOWNWARD,
    CLEAR_FAULT,
    STOP,
};

struct ControlCommand {
    CommandId id    = CommandId::NONE;
    float     value = 0.0f;
};

struct ControlDiagnostics {
    uint32_t     last_exec_us   = 0;
    uint32_t     max_exec_us    = 0;
    uint32_t     overrun_count  = 0;
    ControlMode  mode           = ControlMode::IDLE;
    ObserverType observer       = ObserverType::LUENBERGER;
    FaultReason  fault_reason   = FaultReason::NONE;
    int64_t      cart_counts    = 0;
    int64_t      pole_counts    = 0;
    float        x              = 0.0f;
    float        theta          = 0.0f;
    float        u_sat          = 0.0f;
    bool         lim_l          = false;
    bool         lim_r          = false;
};

class Controller {
public:
    static constexpr float kBenchMaxVolts = 2.0f;

    bool begin(Sensors* sensors, Actuator* actuator, Telemetry* telemetry);

    // Enqueue a CLI command from Core 0 to be applied synchronously on Core 1.
    bool sendCommand(const ControlCommand& cmd);

    // Execute one deterministic 5 ms control tick on Core 1.
    void step(uint32_t t_ms);

    // Thread-safe snapshot of latest diagnostics for Core 0 CLI (`d` / `BENCH`).
    ControlDiagnostics getDiagnostics() const;

    static const char* modeName(ControlMode m);
    static const char* observerName(ObserverType o);
    static const char* faultName(FaultReason r);

private:
    void processCommands(SensorReading& meas);
    void enterFault(FaultReason reason);
    void updateObserver(const SensorReading& meas, float u_sat);
    void resetObserverToMeasurement(const SensorReading& meas);

    Sensors*   sensors_   = nullptr;
    Actuator*  actuator_  = nullptr;
    Telemetry* telemetry_ = nullptr;

    QueueHandle_t cmd_queue_ = nullptr;
    mutable portMUX_TYPE diag_mux_ = portMUX_INITIALIZER_UNLOCKED;

    ControlMode  mode_         = ControlMode::IDLE;
    ObserverType observer_     = ObserverType::LUENBERGER;
    FaultReason  fault_reason_ = FaultReason::NONE;

    float open_loop_v_ = 0.0f;
    float bench_v_     = 0.0f;
    float x_hat_[4]    = {0.0f, 0.0f, 0.0f, 0.0f};

    ControlDiagnostics diag_{};
};
