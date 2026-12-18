#ifndef AS5048A_HPP
#define AS5048A_HPP

#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_timer.h"
#include <optional>

class AS5048A {
public:
    // Konfigurierbare Pin-Zuordnung im Konstruktor
    AS5048A(gpio_num_t miso, gpio_num_t mosi, gpio_num_t clk, gpio_num_t cs, spi_host_device_t host = SPI3_HOST);
    ~AS5048A();

    // Initialisiert den SPI-Bus und das Device
    esp_err_t begin(uint32_t clock_speed_hz = 2000000);

    // Liest den aktuellen Winkel aus (RAW 14-Bit und/oder Grad 0-360°)
    float readAngle(uint16_t *raw_out = nullptr, float *velocity_deg_s = nullptr);

    // Set the angle jump reference
    void setAngleJumpReference(std::optional<float> ref_angle = std::nullopt, const float& angle = 0.0f, const float& velocity = 0.0f);

    bool isReferenced() const;
    void resetVelocityFilter() {
        m_filtered_velocity_deg_s = 0.0f;
        m_last_velocity_deg_s = 0.0f;
        m_is_first_read = true;
    }

private:
    gpio_num_t m_miso;
    gpio_num_t m_mosi;
    gpio_num_t m_clk;
    gpio_num_t m_cs;
    spi_host_device_t m_host;
    spi_device_handle_t m_spi_handle;

    // Variablen für Geschwindigkeitsberechnung & Angle Wrapping
    float m_last_angle_deg = 0.0f;
    int64_t m_last_time_us = 0;
    float m_last_velocity_deg_s = 0.0f;
    bool m_is_first_read = true;

    // Filter für die Winkelgeschwindigkeit (EMA)
    float m_filtered_velocity_deg_s = 0.0f;
    float m_velocity_alpha = 0.03f; // Glättungsfaktor (0.0 = extrem gefiltert/träge, 1.0 = ungefiltert)

    // reference angle
    float m_jump_reference_angle_ = 0.0f;
    bool is_referenced = false;
    int64_t stable_since_us = 0;
    bool has_stable_start = false;

    static uint16_t calculateEvenParity(uint16_t value);
    uint16_t transfer(uint16_t command);
    uint16_t clearError();

    // constants
    static constexpr float DEG_PER_TICK = 360.0f / 16384.0f;
    static constexpr int64_t hold_duration_us_ = static_cast<int64_t>(1000) * 1000LL; // 1s hold time
};

#endif // AS5048A_HPP