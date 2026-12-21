#pragma once

#include <cstdint>
#include "esp_err.h"
#include "states.hpp"

struct TelemetrySnapshot {
    uint32_t seq = 0;
    uint32_t uptime_ms = 0;
    float angle_pendel = 0.0f;
    float pendel_speed_deg_s = 0.0f;
    float angle_arm = 0.0f;
    float arm_speed_deg_s = 0.0f;
    float current = 0.0f;
    float motor_pwm_duty = 0.0f;
    float optimal_torque = 0.0f;
    State state = State::Referencing;
};

namespace telemetry_ap {

esp_err_t start(const char* ssid = "Pendel",
                const char* password = "", // leer = offen (sonst >= 8 Zeichen)
                uint8_t channel = 6,
                uint8_t max_conn = 4,
                const char* hostname = "pendel");

void stop();

// Non-blocking aus log_task (Core 0) aufrufen
void publish(const TelemetrySnapshot& snap);

} // namespace telemetry_ap