#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdlib.h>
#include <string.h>

#include "actuator.h"
#include "config_generated.h"
#include "control.h"
#include "pins.h"
#include "sensors.h"
#include "telemetry.h"

// Guarantee pdMS_TO_TICKS(5) is exact 5 ticks (5.0 ms) at 1000 Hz tick rate
static_assert(configTICK_RATE_HZ == 1000, "FreeRTOS configTICK_RATE_HZ must be 1000 Hz for exact 5 ms vTaskDelayUntil!");

namespace {

constexpr uint32_t    kSerialBaud         = 460800;
constexpr TickType_t  kControlPeriodTicks = pdMS_TO_TICKS(5);  // 200 Hz
constexpr UBaseType_t kControlPriority    = 5;
constexpr UBaseType_t kLoggingPriority    = 1;
constexpr BaseType_t  kControlCore        = 1;
constexpr BaseType_t  kLoggingCore        = 0;

Sensors    g_sensors;
Actuator   g_actuator;
Telemetry  g_telemetry;
Controller g_controller;

char   g_cli_buf[64];
size_t g_cli_len = 0;

void printDiagLine() {
    const ControlDiagnostics d = g_controller.getDiagnostics();
    Serial.printf(
        "# DIAG mode=%s fault=%s obs=%s exec_us=%lu max_us=%lu overruns=%lu dropped=%lu pins_verified=%d\n",
        Controller::modeName(d.mode),
        Controller::faultName(d.fault_reason),
        Controller::observerName(d.observer),
        static_cast<unsigned long>(d.last_exec_us),
        static_cast<unsigned long>(d.max_exec_us),
        static_cast<unsigned long>(d.overrun_count),
        static_cast<unsigned long>(g_telemetry.droppedCount()),
        PINS_VERIFIED);
}

void printBenchLine() {
    const ControlDiagnostics d = g_controller.getDiagnostics();
    const float theta_deg = d.theta * 57.2957795f;
    Serial.printf(
        "# BENCH cart_cnt=%lld pole_cnt=%lld x=%.4f m theta=%.4f rad (%.2f deg) lim_l=%d lim_r=%d u_sat=%.2f V\n",
        static_cast<long long>(d.cart_counts),
        static_cast<long long>(d.pole_counts),
        static_cast<double>(d.x),
        static_cast<double>(d.theta),
        static_cast<double>(theta_deg),
        d.lim_l ? 1 : 0,
        d.lim_r ? 1 : 0,
        static_cast<double>(d.u_sat));
}

void handleCliLine(char* line) {
    // Trim leading whitespace
    while (*line == ' ' || *line == '\t') {
        ++line;
    }
    // Trim trailing whitespace/CR/LF
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' ||
                       line[len - 1] == ' '  || line[len - 1] == '\t')) {
        line[--len] = '\0';
    }
    if (len == 0) {
        return;
    }

    ControlCommand cmd{};

    if (strcmp(line, "s") == 0) {
        cmd.id = CommandId::STOP;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD STOP -> IDLE (0 V)");
    } else if (strcmp(line, "r") == 0) {
        cmd.id = CommandId::CLEAR_FAULT;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD CLEAR_FAULT -> IDLE");
    } else if (strcmp(line, "m0") == 0) {
        cmd.id = CommandId::SET_IDLE;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD m0 -> IDLE");
    } else if (strncmp(line, "m1", 2) == 0 && (line[2] == ' ' || line[2] == '\t')) {
        char* endptr = nullptr;
        const float v = strtof(line + 3, &endptr);
        if (endptr != line + 3) {
            cmd.id    = CommandId::SET_OPEN_LOOP;
            cmd.value = v;
            g_controller.sendCommand(cmd);
            Serial.printf("# CMD m1 -> OPEN_LOOP V=%.3f (clamped to +/-%.2f V)\n",
                          static_cast<double>(v), static_cast<double>(cfg::V_MAX));
        } else {
            Serial.println("# ERR Usage: m1 <V>");
        }
    } else if (strcmp(line, "m2") == 0) {
        cmd.id = CommandId::SET_CLOSED_LOOP_CTRL;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD m2 -> CLOSED_LOOP_CTRL (DLQR + filtered FD)");
    } else if (strcmp(line, "m3") == 0) {
        cmd.id = CommandId::SET_CLOSED_LOOP_OBS;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD m3 -> CLOSED_LOOP_OBS (DLQR + observer)");
    } else if (strcmp(line, "m4") == 0) {
        cmd.id = CommandId::SET_BENCH;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD m4 -> BENCH (use `j <V>` <= 2.0 V, `z`, `zd`, `s`)");
    } else if (strncmp(line, "j", 1) == 0 && (line[1] == ' ' || line[1] == '\t')) {
        char* endptr = nullptr;
        const float v = strtof(line + 2, &endptr);
        if (endptr != line + 2) {
            cmd.id    = CommandId::BENCH_JOG;
            cmd.value = v;
            g_controller.sendCommand(cmd);
            Serial.printf("# CMD j -> BENCH jog V=%.3f (clamped to +/-%.2f V)\n",
                          static_cast<double>(v), static_cast<double>(Controller::kBenchMaxVolts));
        } else {
            Serial.println("# ERR Usage: j <V>");
        }
    } else if (strcmp(line, "o0") == 0) {
        cmd.id = CommandId::SET_OBSERVER_LUEN;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD o0 -> Observer = L_LUEN");
    } else if (strcmp(line, "o1") == 0) {
        cmd.id = CommandId::SET_OBSERVER_KALMAN;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD o1 -> Observer = L_KALMAN");
    } else if (strcmp(line, "z") == 0) {
        cmd.id = CommandId::ZERO_UPRIGHT;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD z -> Zeroed cart=0, pole=0 rad (upright) [IDLE/BENCH only]");
    } else if (strcmp(line, "zd") == 0) {
        cmd.id = CommandId::ZERO_DOWNWARD;
        g_controller.sendCommand(cmd);
        Serial.println("# CMD zd -> Zeroed cart=0, pole=pi rad (hanging down) [IDLE/BENCH only]");
    } else if (strcmp(line, "d") == 0) {
        printDiagLine();
    } else {
        Serial.printf("# ERR Unknown command: '%s'\n", line);
    }
}

void pollSerialCli() {
    while (Serial.available() > 0) {
        const int ch = Serial.read();
        if (ch < 0) {
            break;
        }
        if (ch == '\n' || ch == '\r') {
            if (g_cli_len > 0) {
                g_cli_buf[g_cli_len] = '\0';
                handleCliLine(g_cli_buf);
                g_cli_len = 0;
            }
        } else if (g_cli_len + 1 < sizeof(g_cli_buf)) {
            g_cli_buf[g_cli_len++] = static_cast<char>(ch);
        }
    }
}

void controlTask(void* /*pvParameters*/) {
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        const uint32_t t_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000LL);
        g_controller.step(t_ms);
        vTaskDelayUntil(&last_wake, kControlPeriodTicks);
    }
}

void loggingTask(void* /*pvParameters*/) {
    uint32_t bench_div = 0;
    TelemetryFrame frame{};

    for (;;) {
        // Parse incoming CLI commands non-blockingly on Core 0
        pollSerialCli();

        // Drain telemetry queue and emit CSV rows
        if (g_telemetry.dequeue(frame, pdMS_TO_TICKS(5))) {
            Telemetry::printCsvRow(frame);

            // While in BENCH mode, emit a human-readable # BENCH line at ~5 Hz (every 40 ticks)
            if (frame.mode == static_cast<uint8_t>(ControlMode::BENCH)) {
                if (++bench_div >= 40) {
                    bench_div = 0;
                    printBenchLine();
                }
            } else {
                bench_div = 0;
            }
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(kSerialBaud);
    delay(200);

    g_actuator.begin();
    g_sensors.begin();
    g_telemetry.begin();
    g_controller.begin(&g_sensors, &g_actuator, &g_telemetry);

    Serial.printf("# BOOT ITB EL4031 Inverted Pendulum Rig #2 | baud=%lu | Ts=%.4f s | PINS_VERIFIED=%d\n",
                  static_cast<unsigned long>(kSerialBaud),
                  static_cast<double>(cfg::TS_SEC),
                  PINS_VERIFIED);
    Telemetry::printHeader();

    xTaskCreatePinnedToCore(
        controlTask,
        "ControlTask",
        4096,
        nullptr,
        kControlPriority,
        nullptr,
        kControlCore);

    xTaskCreatePinnedToCore(
        loggingTask,
        "LoggingTask",
        4096,
        nullptr,
        kLoggingPriority,
        nullptr,
        kLoggingCore);
}

void loop() {
    // All real-time work runs in pinned FreeRTOS tasks on Core 1 and Core 0.
    vTaskDelay(pdMS_TO_TICKS(1000));
}
