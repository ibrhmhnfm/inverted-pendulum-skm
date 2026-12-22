#include "telemetry.h"

#include <Arduino.h>
#include <stdio.h>

bool Telemetry::begin() {
    queue_ = xQueueCreate(kQueueDepth, sizeof(TelemetryFrame));
    dropped_count_.store(0, std::memory_order_relaxed);
    return queue_ != nullptr;
}

bool Telemetry::enqueue(const TelemetryFrame& frame) {
    if (queue_ == nullptr) {
        return false;
    }
    if (xQueueSend(queue_, &frame, 0) != pdTRUE) {
        dropped_count_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

bool Telemetry::dequeue(TelemetryFrame& out, TickType_t wait_ticks) {
    if (queue_ == nullptr) {
        return false;
    }
    return xQueueReceive(queue_, &out, wait_ticks) == pdTRUE;
}

void Telemetry::printHeader() {
    Serial.println(kCsvHeader);
}

void Telemetry::printCsvRow(const TelemetryFrame& f) {
    char buf[192];
    const int n = snprintf(
        buf,
        sizeof(buf),
        "%lu,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%u,%u,%u\n",
        static_cast<unsigned long>(f.t_ms),
        static_cast<unsigned>(f.mode),
        static_cast<double>(f.x),
        static_cast<double>(f.xd),
        static_cast<double>(f.theta),
        static_cast<double>(f.thetad),
        static_cast<double>(f.x_hat),
        static_cast<double>(f.xd_hat),
        static_cast<double>(f.th_hat),
        static_cast<double>(f.thd_hat),
        static_cast<double>(f.u_cmd),
        static_cast<double>(f.u_sat),
        static_cast<unsigned>(f.lim_l),
        static_cast<unsigned>(f.lim_r),
        static_cast<unsigned>(f.overrun));
    if (n > 0) {
        Serial.write(reinterpret_cast<const uint8_t*>(buf), static_cast<size_t>(n));
    }
}
