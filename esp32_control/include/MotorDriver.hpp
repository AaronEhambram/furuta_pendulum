#pragma once

#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/gpio.h"
#include "hal/gpio_types.h"
#include "esp_err.h"

class MotorDriver {
public:
    struct Config {
        gpio_num_t pin_rpwm;     // PWM Vorwärts
        gpio_num_t pin_lpwm;     // PWM Rückwärts
        gpio_num_t pin_r_en;     // Enable Right
        gpio_num_t pin_l_en;     // Enable Left
        gpio_num_t pin_r_is;     // Current Sense Vorwärts (Analog Input)
        gpio_num_t pin_l_is;     // Current Sense Rückwärts (Analog Input)
        
        adc_unit_t adc_unit;     // z. B. ADC_UNIT_1
        adc_channel_t adc_ch_r;  // ADC-Kanal für R_IS
        adc_channel_t adc_ch_l;  // ADC-Kanal für L_IS
        
        ledc_timer_t timer;      // LEDC Timer (z. B. LEDC_TIMER_0)
        ledc_channel_t ch_r;     // LEDC Channel R (z. B. LEDC_CHANNEL_0)
        ledc_channel_t ch_l;     // LEDC Channel L (z. B. LEDC_CHANNEL_1)
        uint32_t pwm_freq_hz;    // Empfohlen: 5000 bis 20000 Hz
    };

    MotorDriver(const Config& config);
    ~MotorDriver();

    esp_err_t init();
    
    /**
     * Setzt Geschwindigkeit und Richtung.
     * @param speed Value von -1.0 (voll rückwärts) bis +1.0 (voll vorwärts).
     */
    esp_err_t setSpeed(float speed);

    /**
     * Liest den aktuellen Motorstrom in Ampere aus.
     * @return Vorzeichenbehafteter Strom (Float) in Ampere (+ vorwärts, - rückwärts).
     */
    float getStreamCurrentAmperes();

private:
    Config config_;
    adc_oneshot_unit_handle_t adc_handle_;
    
    // K_is Übersetzungshilfswert des BTS7960 (ca. 8500)
    static constexpr float K_IS = 8500.0f;
    static constexpr float R_IS_OHM = 1000.0f; // Standard-Widerstand auf IBT_2
    
    // Spannungsteiler am ADC-Eingang (falls verbaut, sonst 1.0f)
    // Beispiel für 10k / 5k Spannungsteiler
    static constexpr float VOLTAGE_DIVIDER_FACTOR = 2.0f; 
};