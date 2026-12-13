#ifndef MCP3008_HPP
#define MCP3008_HPP

#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_err.h"

class MCP3008 {
public:
    // Konfigurierbare Pin-Zuordnung im Konstruktor (analog zum AS5048A)
    MCP3008(gpio_num_t miso, gpio_num_t mosi, gpio_num_t clk, gpio_num_t cs, spi_host_device_t host = SPI3_HOST);
    ~MCP3008();

    // Initialisiert den SPI-Bus und das Device (SPI Mode 0 für MCP3008)
    esp_err_t begin(uint32_t clock_speed_hz = 2000000);

    // Liest den rohen 10-Bit ADC-Wert (0 - 1023) eines Kanals aus (0 bis 7)
    uint16_t readRaw(uint8_t channel);

    // Automatische Nullpunkt-Kalibrierung (0A Offset im Stillstand ermitteln)
    esp_err_t calibrateZeroOffset(uint8_t channel, float vref = 5.2f);

    // Berechnet und gibt den Strom in Ampere aus (für ACS758: 40 mV/A, Offset-Korrektur)
    float readCurrent(uint8_t channel, float vref = 5.2f, float sensitivity = 0.04f);

private:
    gpio_num_t m_miso;
    gpio_num_t m_mosi;
    gpio_num_t m_clk;
    gpio_num_t m_cs;
    spi_host_device_t m_host;
    spi_device_handle_t m_spi_handle;

    float m_zero_current_voltage = 2.5f; // Standard-Offset bei 5V Vref
    float filtered_current_ = 0.0f;
    float alpha_current_ = 0.25f;
};

#endif // MCP3008_HPP