#include "MotorDriver.hpp"
#include "driver/gpio.h"
#include "esp_log.h"
#include <cmath>

static const char* TAG = "MotorDriver";

MotorDriver::MotorDriver(const Config& config) 
    : config_(config), adc_handle_(nullptr) {}

MotorDriver::~MotorDriver() {
    if (adc_handle_) {
        adc_oneshot_del_unit(adc_handle_);
    }
}

esp_err_t MotorDriver::init() {
    // 1. Enable-Pins konfigurieren
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << config_.pin_r_en) | (1ULL << config_.pin_l_en);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    // Treiber aktivieren
    gpio_set_level(config_.pin_r_en, 1);
    gpio_set_level(config_.pin_l_en, 1);

    // 2. LEDC Timer Konfiguration
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .duty_resolution  = LEDC_TIMER_10_BIT, // 0 - 1023
        .timer_num        = config_.timer,
        .freq_hz          = config_.pwm_freq_hz,
        .clk_cfg          = LEDC_AUTO_CLK,
        .deconfigure      = false
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // LEDC Channel R (Vorwärts)
    ledc_channel_config_t ledc_ch_r = {
        .gpio_num       = config_.pin_rpwm,
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = config_.ch_r,
        .intr_type      = LEDC_INTR_DISABLE,
        .timer_sel      = config_.timer,
        .duty           = 0,
        .hpoint         = 0,
        .sleep_mode     = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD,
        .flags          = {0},
        .deconfigure      = false
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_ch_r));

    // LEDC Channel L (Rückwärts)
    ledc_channel_config_t ledc_ch_l = {
        .gpio_num       = config_.pin_lpwm,
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = config_.ch_l,
        .intr_type      = LEDC_INTR_DISABLE,
        .timer_sel      = config_.timer,
        .duty           = 0,
        .hpoint         = 0,
        .sleep_mode     = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD,
        .flags          = {0},
        .deconfigure      = false
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_ch_l));

    // 3. ADC Oneshot Unit initialisieren
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id = config_.adc_unit,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc_handle_));

    adc_oneshot_chan_cfg_t chan_config = {
        .atten = ADC_ATTEN_DB_12, // 0 - 3.3V Messbereich
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle_, config_.adc_ch_r, &chan_config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle_, config_.adc_ch_l, &chan_config));

    ESP_LOGI(TAG, "MotorDriver erfolgreich initialisiert.");
    return ESP_OK;
}

esp_err_t MotorDriver::setSpeed(float speed) {
    // Sichern gegen Überschreitung
    if (speed > 1.0f) speed = 1.0f;
    if (speed < -1.0f) speed = -1.0f;

    // 10-Bit Duty-Cycle: 0 bis 1023
    uint32_t duty = static_cast<uint32_t>(std::abs(speed) * 1023.0f);

    if (speed > 0.0f) {
        // Vorwärts
        ledc_set_duty(LEDC_LOW_SPEED_MODE, config_.ch_r, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, config_.ch_r);
        
        ledc_set_duty(LEDC_LOW_SPEED_MODE, config_.ch_l, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, config_.ch_l);
    } else if (speed < 0.0f) {
        // Rückwärts
        ledc_set_duty(LEDC_LOW_SPEED_MODE, config_.ch_r, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, config_.ch_r);

        ledc_set_duty(LEDC_LOW_SPEED_MODE, config_.ch_l, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, config_.ch_l);
    } else {
        // Stopp
        ledc_set_duty(LEDC_LOW_SPEED_MODE, config_.ch_r, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, config_.ch_r);
        
        ledc_set_duty(LEDC_LOW_SPEED_MODE, config_.ch_l, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, config_.ch_l);
    }

    return ESP_OK;
}

float MotorDriver::getStreamCurrentAmperes() {
    int raw_r = 0, raw_l = 0;
    
    // ADC Werte einlesen
    adc_oneshot_read(adc_handle_, config_.adc_ch_r, &raw_r);
    adc_oneshot_read(adc_handle_, config_.adc_ch_l, &raw_l);

    // Umrechnung ADC-Raw (0-4095) in Spannung an Pin (0-3.3V)
    float voltage_r = (raw_r / 4095.0f) * 3.3f * VOLTAGE_DIVIDER_FACTOR;
    float voltage_l = (raw_l / 4095.0f) * 3.3f * VOLTAGE_DIVIDER_FACTOR;

    // I_motor = (V_is / R_is) * K_is
    float current_r = (voltage_r / R_IS_OHM) * K_IS;
    float current_l = (voltage_l / R_IS_OHM) * K_IS;

    // Vorzeichen anhand des größeren Pegels bestimmen
    if (current_r >= current_l) {
        return current_r;
    } else {
        return -current_l;
    }
}