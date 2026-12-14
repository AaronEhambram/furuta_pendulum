#include "as5048a.hpp"
#include <cstring>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "math.h"

static const char *TAG = "AS5048A";

#define AS5048A_CMD_READ    0x4000
#define AS5048A_REG_ANGLE   0x3FFF
#define AS5048A_REG_NOP     0x0000

AS5048A::AS5048A(gpio_num_t miso, gpio_num_t mosi, gpio_num_t clk, gpio_num_t cs, spi_host_device_t host)
    : m_miso(miso), m_mosi(mosi), m_clk(clk), m_cs(cs), m_host(host), m_spi_handle(nullptr) {}

AS5048A::~AS5048A() {
    if (m_spi_handle) {
        spi_bus_remove_device(m_spi_handle);
    }
}

uint16_t AS5048A::calculateEvenParity(uint16_t value) {
    uint16_t v = value & 0x7FFFU;
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1U;
}

esp_err_t AS5048A::begin(uint32_t clock_speed_hz) {
    esp_err_t ret;

    spi_bus_config_t buscfg = {};
    buscfg.miso_io_num = m_miso;
    buscfg.mosi_io_num = m_mosi;
    buscfg.sclk_io_num = m_clk;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = 32;

    ret = spi_bus_initialize(m_host, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "SPI Bus Initialisierung fehlgeschlagen: %s", esp_err_to_name(ret));
        return ret;
    }

    spi_device_interface_config_t devcfg = {};
    // 1 MHz reicht für Winkeldaten völlig aus und eliminiert Signal-Glitches
    devcfg.clock_speed_hz = clock_speed_hz; 
    devcfg.mode = 1;                         // SPI Mode 1 (CPOL=0, CPHA=1)
    devcfg.spics_io_num = m_cs;
    devcfg.queue_size = 7;

    // --- WICHTIG FÜR AS5048A TIMING ---
    // cs_ena_pretrans: Verzögerung nach CS-LOW vor dem 1. Clock-Puls (in SPI Clock Cycles)
    devcfg.cs_ena_pretrans = 2; 
    // cs_ena_posttrans: Hält CS nach der Transaktion noch min. 1 Clock Cycle LOW
    devcfg.cs_ena_posttrans = 1;

    ret = spi_bus_add_device(m_host, &devcfg, &m_spi_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Device konnte nicht hinzugefügt werden: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "AS5048A erfolgreich initialisiert.");
    return ESP_OK;
}

uint16_t AS5048A::transfer(uint16_t command) {
    // Read-Bit setzen
    command |= AS5048A_CMD_READ;

    // Gerade Parität berechnen über Bits 0..14
    uint16_t temp = command & 0x7FFF;
    if (calculateEvenParity(temp)) {
        command |= 0x8000; // Bit 15 ist das Paritätsbit
    }

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));

    uint16_t tx_data = SPI_SWAP_DATA_TX(command, 16);
    uint16_t rx_data = 0;

    t.length = 16;
    t.tx_buffer = &tx_data;
    t.rx_buffer = &rx_data;

    esp_err_t ret = spi_device_transmit(m_spi_handle, &t);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI Transfer fehlerhaft: %s", esp_err_to_name(ret));
        return 0;
    }

    return SPI_SWAP_DATA_RX(rx_data, 16);
}

uint16_t AS5048A::clearError() {
    // Register 0x0001 (Clear Error Flag) anfordern
    transfer(0x0001);
    // Antwortergebnis auslesen
    return transfer(AS5048A_REG_NOP);
}

static inline float wrapTo180(float angle_deg) {
    if (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    } else if (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

float AS5048A::readAngle(uint16_t *raw_out, float *velocity_deg_s) {
    // 1. SPI Read Anforderung senden
    transfer(AS5048A_REG_ANGLE);

    // Kurze Pause für sauberes CSn-Timing (t_CSn)
    esp_rom_delay_us(1);

    // 2. Zeitstempel in Mikrosekunden erfassen
    int64_t current_time_us = esp_timer_get_time();

    // 3. Antwort abholen
    uint16_t response = transfer(AS5048A_REG_NOP);

    if (response & 0x4000) {
        esp_rom_delay_us(1);
        uint16_t err_reg = clearError();
        ESP_LOGW(TAG, "AS5048A Error Register Inhalt: 0x%04X", err_reg);

        if (err_reg & 0x0001) ESP_LOGE(TAG, " -> Paritätsfehler!");
        if (err_reg & 0x0002) ESP_LOGE(TAG, " -> Ungültiger Befehl!");
        if (err_reg & 0x0004) ESP_LOGE(TAG, " -> Framing Error!");
    }

    uint16_t raw = response & 0x3FFF;
    if (raw_out) *raw_out = raw;

    // Umrechnung RAW in Grad (-180° .. 180°)
    const float sensor_deg = static_cast<float>(raw) * DEG_PER_TICK;
    const float current_angle_deg = wrapTo180(sensor_deg - m_jump_reference_angle_ - 180.0f);

    // Geschwindigkeitsberechnung (nur ab der zweiten Messung gültig)
    if (m_is_first_read) {
        m_last_angle_deg = current_angle_deg;
        m_last_time_us = current_time_us;
        m_last_velocity_deg_s = 0.0f;
        m_filtered_velocity_deg_s = 0.0f;
        m_is_first_read = false;
    } else {
        // Delta Zeit in Sekunden
        float dt = (float)(current_time_us - m_last_time_us) / 1000000.0f;

        // Divisionsfehler bei zu schnellen Abfragen verhindern
        if (dt > 0.000001f) {
            // Delta Winkel berechnen
            float delta_angle = current_angle_deg - m_last_angle_deg;

            // --- ANGLE WRAPPING (Abbildung auf -180° bis +180°) ---
            while (delta_angle > 180.0f)  delta_angle -= 360.0f;
            while (delta_angle < -180.0f) delta_angle += 360.0f;

            // Winkelgeschwindigkeit in Grad / Sekunde
            float raw_velocity = delta_angle / dt;

            // --- Exponential Moving Average (EMA) Filter ---
            // Formel: filtered = (alpha * raw) + ((1.0 - alpha) * last_filtered)
            m_filtered_velocity_deg_s = (m_velocity_alpha * raw_velocity) + ((1.0f - m_velocity_alpha) * m_filtered_velocity_deg_s);
            m_last_velocity_deg_s = m_filtered_velocity_deg_s;

            // Werte für nächsten Aufruf aktualisieren
            m_last_angle_deg = current_angle_deg;
            m_last_time_us = current_time_us;
        }
    }

    if (velocity_deg_s) {
        *velocity_deg_s = m_last_velocity_deg_s;
    }

    return current_angle_deg;
}

void AS5048A::setAngleJumpReference(std::optional<float> angle) {
    int64_t stable_since_us = 0;
    bool has_stable_start = false;

    if (angle.has_value()) {
        m_jump_reference_angle_ = angle.value();
        m_is_first_read = true;
        is_referenced = true;
        return;
    }

    while (!is_referenced) {
        uint16_t raw_angle = 0;
        float velocity = 0.0f;
        readAngle(&raw_angle, &velocity);

        const int64_t now_us = esp_timer_get_time();

        // Prüfen, ob Geschwindigkeit unter 10.0 °/s (Betrag, also vorwärts & rückwärts) liegt
        if (fabsf(velocity) < 10.0f) {
            if (!has_stable_start) {
                stable_since_us = now_us;
                has_stable_start = true;
            }

            // 1 Sekunde (1.000.000 µs) ununterbrochen unter dem Schwellwert?
            if ((now_us - stable_since_us) >= hold_duration_us_) {
                m_jump_reference_angle_ = static_cast<float>(raw_angle) * DEG_PER_TICK;
                is_referenced = true;
                m_is_first_read = true;
                return;
            }
        } else {
            // Sobald der Schwellwert überschritten wird, Zeitmessung neu starten
            has_stable_start = false;
            stable_since_us = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

bool AS5048A::isReferenced() const {
    return is_referenced;
}
