#include "mcp3008.hpp"
#include <cstring>
#include "esp_log.h"
#include "esp_rom_sys.h"

static const char *TAG = "MCP3008";

MCP3008::MCP3008(gpio_num_t miso, gpio_num_t mosi, gpio_num_t clk, gpio_num_t cs, spi_host_device_t host)
    : m_miso(miso), m_mosi(mosi), m_clk(clk), m_cs(cs), m_host(host), m_spi_handle(nullptr) {}

MCP3008::~MCP3008() {
    if (m_spi_handle) {
        spi_bus_remove_device(m_spi_handle);
    }
}

esp_err_t MCP3008::begin(uint32_t clock_speed_hz) {
    esp_err_t ret;

    // SPI-Bus Konfiguration (Hinweis: Falls der Bus durch den AS5048A 
    // bereits initialisiert wurde, fängt ESP_ERR_INVALID_STATE dies sauber ab)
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
    devcfg.clock_speed_hz = clock_speed_hz; // 1 MHz ist für den MCP3008 ideal und sicher
    devcfg.mode = 0;                          // SPI Mode 0 (CPOL=0, CPHA=0) für MCP3008 zwingend!
    devcfg.spics_io_num = m_cs;
    devcfg.queue_size = 7;

    ret = spi_bus_add_device(m_host, &devcfg, &m_spi_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Device konnte nicht hinzugefügt werden: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "MCP3008 erfolgreich initialisiert.");
    return ESP_OK;
}

uint16_t MCP3008::readRaw(uint8_t channel) {
    if (channel > 7) {
        ESP_LOGW(TAG, "Ungültiger Kanal gewählt: %d (erlaubt: 0-7)", channel);
        return 0;
    }

    uint8_t tx_data[3] = {0};
    uint8_t rx_data[3] = {0};

    // MCP3008 SPI-Protokoll (Single-Ended Mode)
    tx_data[0] = 0x01;                             // Start-Bit
    tx_data[1] = 0x80 | ((channel & 0x07) << 4);   // SGL/DIFF=1 (Single) + Kanal-Adresse
    tx_data[2] = 0x00;                             // Dummy-Byte

    spi_transaction_t t = {};
    t.length = 24; // 3 Bytes (24 Bits) übertragen
    t.tx_buffer = tx_data;
    t.rx_buffer = rx_data;

    esp_err_t ret = spi_device_transmit(m_spi_handle, &t);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI Transfer fehlgeschlagen: %s", esp_err_to_name(ret));
        return 0;
    }

    // 10-Bit Ergebnis aus Byte 1 (unterste 2 Bits) und Byte 2 zusammenfügen
    uint16_t result = ((rx_data[1] & 0x03) << 8) | rx_data[2];
    return result;
}

esp_err_t MCP3008::calibrateZeroOffset(uint8_t channel, float vref) {
    ESP_LOGI(TAG, "Kalibriere 0A-Offset auf Kanal %d... Motor bitte ausgeschaltet lassen!", channel);
    float sum = 0.0f;
    int samples = 100;

    for (int i = 0; i < samples; i++) {
        uint16_t raw = readRaw(channel);
        sum += (raw / 1023.0f) * vref;
        esp_rom_delay_us(5000); // 5 ms Pause zwischen den Messungen
    }

    m_zero_current_voltage = sum / (float)samples;
    ESP_LOGI(TAG, "Offset erfolgreich kalibriert: %.4f V (Erwartet ~2.5V)", m_zero_current_voltage);
    return ESP_OK;
}

float MCP3008::readCurrent(uint8_t channel, float vref, float sensitivity) {
    uint16_t raw = readRaw(channel);
    
    // Rohen ADC-Wert in Spannung (Volt) umrechnen
    float voltage = (raw / 1023.0f) * vref;
    
    // Strom in Ampere berechnen (Differenz zum kalibrierten Nullpunkt geteilt durch Empfindlichkeit)
    float current = (voltage - m_zero_current_voltage) / sensitivity;
    filtered_current_ = alpha_current_ * current + (1.0f - alpha_current_) * filtered_current_;
    
    return filtered_current_;
}