#include "control.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <math.h>

#include "config_generated.h"

namespace {
constexpr uint32_t kPeriodUs = 5000;  // 5 ms = 200 Hz
}  // namespace

const char* Controller::modeName(ControlMode m) {
    switch (m) {
        case ControlMode::IDLE:             return "IDLE";
        case ControlMode::OPEN_LOOP:        return "OPEN_LOOP";
        case ControlMode::CLOSED_LOOP_CTRL: return "CLOSED_LOOP_CTRL";
        case ControlMode::CLOSED_LOOP_OBS:  return "CLOSED_LOOP_OBS";
        case ControlMode::BENCH:            return "BENCH";
        case ControlMode::FAULT:            return "FAULT";
        default:                            return "UNKNOWN";
    }
}

const char* Controller::observerName(ObserverType o) {
    return (o == ObserverType::KALMAN) ? "KALMAN" : "LUEN";
}

const char* Controller::faultName(FaultReason r) {
    switch (r) {
        case FaultReason::NONE:       return "NONE";
        case FaultReason::LIMIT_SW:   return "LIMIT_SW";
        case FaultReason::CART_XLIM:  return "CART_XLIM";
        case FaultReason::POLE_ANGLE: return "POLE_ANGLE";
        default:                      return "UNKNOWN";
    }
}

bool Controller::begin(Sensors* sensors, Actuator* actuator, Telemetry* telemetry) {
    sensors_   = sensors;
    actuator_  = actuator;
    telemetry_ = telemetry;

    cmd_queue_ = xQueueCreate(16, sizeof(ControlCommand));
    mode_         = ControlMode::IDLE;
    observer_     = ObserverType::LUENBERGER;
    fault_reason_ = FaultReason::NONE;
    open_loop_v_  = 0.0f;
    bench_v_      = 0.0f;
    for (int i = 0; i < 4; ++i) {
        x_hat_[i] = 0.0f;
    }

    if (actuator_ != nullptr) {
        actuator_->stop();
    }
    return cmd_queue_ != nullptr;
}

bool Controller::sendCommand(const ControlCommand& cmd) {
    if (cmd_queue_ == nullptr) {
        return false;
    }
    return xQueueSend(cmd_queue_, &cmd, 0) == pdTRUE;
}

ControlDiagnostics Controller::getDiagnostics() const {
    ControlDiagnostics copy;
    portENTER_CRITICAL(&diag_mux_);
    copy = diag_;
    portEXIT_CRITICAL(&diag_mux_);
    return copy;
}

void Controller::resetObserverToMeasurement(const SensorReading& meas) {
    x_hat_[0] = meas.x;
    x_hat_[1] = 0.0f;
    x_hat_[2] = meas.theta;
    x_hat_[3] = 0.0f;
}

void Controller::enterFault(FaultReason reason) {
    mode_         = ControlMode::FAULT;
    fault_reason_ = reason;
    open_loop_v_  = 0.0f;
    bench_v_      = 0.0f;
    if (actuator_ != nullptr) {
        actuator_->stop();
    }
}

void Controller::processCommands(SensorReading& meas) {
    ControlCommand cmd;
    while (xQueueReceive(cmd_queue_, &cmd, 0) == pdTRUE) {
        switch (cmd.id) {
            case CommandId::STOP:
                mode_         = ControlMode::IDLE;
                fault_reason_ = FaultReason::NONE;
                open_loop_v_  = 0.0f;
                bench_v_      = 0.0f;
                actuator_->stop();
                break;

            case CommandId::CLEAR_FAULT:
                if (mode_ == ControlMode::FAULT) {
                    mode_         = ControlMode::IDLE;
                    fault_reason_ = FaultReason::NONE;
                    open_loop_v_  = 0.0f;
                    bench_v_      = 0.0f;
                    actuator_->stop();
                }
                break;

            case CommandId::SET_IDLE:
                if (mode_ != ControlMode::FAULT) {
                    mode_        = ControlMode::IDLE;
                    open_loop_v_ = 0.0f;
                    bench_v_     = 0.0f;
                    actuator_->stop();
                }
                break;

            case CommandId::SET_OPEN_LOOP:
                if (mode_ == ControlMode::IDLE || mode_ == ControlMode::OPEN_LOOP) {
                    if (mode_ == ControlMode::IDLE) {
                        resetObserverToMeasurement(meas);
                    }
                    mode_ = ControlMode::OPEN_LOOP;
                    float v = cmd.value;
                    if (v > cfg::V_MAX) v = cfg::V_MAX;
                    if (v < -cfg::V_MAX) v = -cfg::V_MAX;
                    open_loop_v_ = v;
                }
                break;

            case CommandId::SET_CLOSED_LOOP_CTRL:
                if (mode_ == ControlMode::IDLE) {
                    // Bumpless startup: initialize x_hat and reset velocity filters
                    sensors_->resetVelocityFilter();
                    meas.xd     = 0.0f;
                    meas.thetad = 0.0f;
                    resetObserverToMeasurement(meas);
                    mode_ = ControlMode::CLOSED_LOOP_CTRL;
                }
                break;

            case CommandId::SET_CLOSED_LOOP_OBS:
                if (mode_ == ControlMode::IDLE) {
                    // Bumpless startup: initialize x_hat and reset velocity filters
                    sensors_->resetVelocityFilter();
                    meas.xd     = 0.0f;
                    meas.thetad = 0.0f;
                    resetObserverToMeasurement(meas);
                    mode_ = ControlMode::CLOSED_LOOP_OBS;
                }
                break;

            case CommandId::SET_BENCH:
                if (mode_ == ControlMode::IDLE || mode_ == ControlMode::BENCH) {
                    mode_    = ControlMode::BENCH;
                    bench_v_ = 0.0f;
                    actuator_->stop();
                }
                break;

            case CommandId::BENCH_JOG:
                if (mode_ == ControlMode::BENCH) {
                    float v = cmd.value;
                    if (v > kBenchMaxVolts) v = kBenchMaxVolts;
                    if (v < -kBenchMaxVolts) v = -kBenchMaxVolts;
                    bench_v_ = v;
                }
                break;

            case CommandId::SET_OBSERVER_LUEN:
                observer_ = ObserverType::LUENBERGER;
                break;

            case CommandId::SET_OBSERVER_KALMAN:
                observer_ = ObserverType::KALMAN;
                break;

            case CommandId::ZERO_UPRIGHT:
                if (mode_ == ControlMode::IDLE || mode_ == ControlMode::BENCH) {
                    sensors_->zeroUpright();
                    sensors_->update(meas);
                    resetObserverToMeasurement(meas);
                }
                break;

            case CommandId::ZERO_DOWNWARD:
                if (mode_ == ControlMode::IDLE || mode_ == ControlMode::BENCH) {
                    sensors_->zeroDownward();
                    sensors_->update(meas);
                    resetObserverToMeasurement(meas);
                }
                break;

            default:
                break;
        }
    }
}

void Controller::updateObserver(const SensorReading& meas, float u_sat) {
    // Predictor update using strictly clamped u_sat (never unclamped u_cmd):
    //   x_hat[k+1] = Ad * x_hat[k] + Bd * u_sat[k] + L * (y[k] - Cd * x_hat[k])
    float y_hat[2] = {0.0f, 0.0f};
    for (int i = 0; i < 2; ++i) {
        float sum = 0.0f;
        for (int j = 0; j < 4; ++j) {
            sum += cfg::Cd[i][j] * x_hat_[j];
        }
        y_hat[i] = sum;
    }

    const float innov[2] = {
        meas.x - y_hat[0],
        Sensors::wrapAngle(meas.theta - y_hat[1]),
    };

    const float (&L)[4][2] = (observer_ == ObserverType::KALMAN) ? cfg::L_KALMAN : cfg::L_LUEN;

    float x_next[4];
    for (int i = 0; i < 4; ++i) {
        float sum = 0.0f;
        for (int j = 0; j < 4; ++j) {
            sum += cfg::Ad[i][j] * x_hat_[j];
        }
        sum += cfg::Bd[i] * u_sat;
        sum += L[i][0] * innov[0] + L[i][1] * innov[1];
        x_next[i] = sum;
    }

    for (int i = 0; i < 4; ++i) {
        x_hat_[i] = x_next[i];
    }
}

void Controller::step(uint32_t t_ms) {
    const int64_t t_start_us = esp_timer_get_time();

    // 1. Sample sensors & filtered finite-difference derivatives
    SensorReading meas;
    sensors_->update(meas);

    // Apply any pending CLI mode/zero commands synchronously on Core 1
    processCommands(meas);

    // 2. Safety checks
    if (mode_ == ControlMode::OPEN_LOOP ||
        mode_ == ControlMode::CLOSED_LOOP_CTRL ||
        mode_ == ControlMode::CLOSED_LOOP_OBS) {
        if (meas.lim_l || meas.lim_r) {
            enterFault(FaultReason::LIMIT_SW);
        } else if (fabsf(meas.x) > cfg::X_LIM) {
            enterFault(FaultReason::CART_XLIM);
        } else if ((mode_ == ControlMode::CLOSED_LOOP_CTRL ||
                    mode_ == ControlMode::CLOSED_LOOP_OBS) &&
                   fabsf(meas.theta) > cfg::THETA_MAX_RAD) {
            // ONLY closed-loop modes fault on pole angle; OPEN_LOOP allows free-swing SysID
            enterFault(FaultReason::POLE_ANGLE);
        }
    } else if (mode_ == ControlMode::BENCH) {
        if (meas.lim_l || meas.lim_r) {
            bench_v_ = 0.0f;
            actuator_->stop();
        }
    }

    // Snapshot x_hat[k] before computing x_hat[k+1] so CSV aligns with u_cmd[k]
    const float x_hat_log[4] = {x_hat_[0], x_hat_[1], x_hat_[2], x_hat_[3]};

    // 3. Compute u_cmd
    float u_cmd = 0.0f;
    switch (mode_) {
        case ControlMode::IDLE:
        case ControlMode::FAULT:
            u_cmd = 0.0f;
            break;

        case ControlMode::OPEN_LOOP:
            u_cmd = open_loop_v_;
            break;

        case ControlMode::BENCH:
            u_cmd = bench_v_;
            break;

        case ControlMode::CLOSED_LOOP_CTRL:
            u_cmd = -(cfg::K_LQR[0] * meas.x +
                      cfg::K_LQR[1] * meas.xd +
                      cfg::K_LQR[2] * meas.theta +
                      cfg::K_LQR[3] * meas.thetad);
            break;

        case ControlMode::CLOSED_LOOP_OBS:
            u_cmd = -(cfg::K_LQR[0] * x_hat_[0] +
                      cfg::K_LQR[1] * x_hat_[1] +
                      cfg::K_LQR[2] * x_hat_[2] +
                      cfg::K_LQR[3] * x_hat_[3]);
            break;
    }

    // 4. Clamp to u_sat and write PWM immediately
    float u_sat = 0.0f;
    if (mode_ == ControlMode::IDLE || mode_ == ControlMode::FAULT) {
        actuator_->stop();
        u_sat = 0.0f;
    } else {
        u_sat = actuator_->writeVoltage(u_cmd);
    }

    // 5. Update observer using clamped u_sat (never unclamped u_cmd)
    if (mode_ == ControlMode::OPEN_LOOP ||
        mode_ == ControlMode::CLOSED_LOOP_CTRL ||
        mode_ == ControlMode::CLOSED_LOOP_OBS) {
        updateObserver(meas, u_sat);
    } else {
        resetObserverToMeasurement(meas);
    }

    // Measure loop execution time and check overrun (> 5000 us)
    const int64_t t_end_us = esp_timer_get_time();
    const uint32_t exec_us = static_cast<uint32_t>(t_end_us - t_start_us);
    const bool overrun     = (exec_us > kPeriodUs);

    // 6. Enqueue telemetry struct non-blockingly for Core 0
    TelemetryFrame frame{};
    frame.t_ms    = t_ms;
    frame.mode    = static_cast<uint8_t>(mode_);
    frame.x       = meas.x;
    frame.xd      = meas.xd;
    frame.theta   = meas.theta;
    frame.thetad  = meas.thetad;
    frame.x_hat   = x_hat_log[0];
    frame.xd_hat  = x_hat_log[1];
    frame.th_hat  = x_hat_log[2];
    frame.thd_hat = x_hat_log[3];
    frame.u_cmd   = u_cmd;
    frame.u_sat   = u_sat;
    frame.lim_l   = meas.lim_l ? 1 : 0;
    frame.lim_r   = meas.lim_r ? 1 : 0;
    frame.overrun = overrun ? 1 : 0;
    telemetry_->enqueue(frame);

    // Update diagnostics snapshot for Core 0
    portENTER_CRITICAL(&diag_mux_);
    diag_.last_exec_us = exec_us;
    if (exec_us > diag_.max_exec_us) {
        diag_.max_exec_us = exec_us;
    }
    if (overrun) {
        diag_.overrun_count++;
    }
    diag_.mode         = mode_;
    diag_.observer     = observer_;
    diag_.fault_reason = fault_reason_;
    diag_.cart_counts  = meas.cart_counts;
    diag_.pole_counts  = meas.pole_counts;
    diag_.x            = meas.x;
    diag_.theta        = meas.theta;
    diag_.u_sat        = u_sat;
    diag_.lim_l        = meas.lim_l;
    diag_.lim_r        = meas.lim_r;
    portEXIT_CRITICAL(&diag_mux_);
}
