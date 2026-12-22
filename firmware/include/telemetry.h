#pragma once

#include <atomic>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

struct TelemetryFrame {
    uint32_t t_ms;
    uint8_t  mode;
    float    x;
    float    xd;
    float    theta;
    float    thetad;
    float    x_hat;
    float    xd_hat;
    float    th_hat;
    float    thd_hat;
    float    u_cmd;
    float    u_sat;
    uint8_t  lim_l;
    uint8_t  lim_r;
    uint8_t  overrun;
};

class Telemetry {
public:
    static constexpr UBaseType_t kQueueDepth = 64;
    static constexpr const char* kCsvHeader =
        "t_ms,mode,x,xd,theta,thetad,x_hat,xd_hat,th_hat,thd_hat,u_cmd,u_sat,lim_l,lim_r,overrun";

    bool begin();

    // Non-blocking enqueue from Core 1 (returns false and increments dropped counter if full).
    bool enqueue(const TelemetryFrame& frame);

    // Pop one frame on Core 0 (blocks up to wait_ticks).
    bool dequeue(TelemetryFrame& out, TickType_t wait_ticks);

    // Format and print one CSV row to Serial (call only from Core 0).
    static void printCsvRow(const TelemetryFrame& f);

    // Print CSV header to Serial (call only from Core 0).
    static void printHeader();

    uint32_t droppedCount() const { return dropped_count_.load(std::memory_order_relaxed); }

private:
    QueueHandle_t queue_ = nullptr;
    std::atomic<uint32_t> dropped_count_{0};
};
