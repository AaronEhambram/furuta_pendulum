#include "MotorDriver.hpp"
#include "driver/gpio.h"
#include "esp_log.h"
#include <algorithm>
#include <cmath>

static const char* TAG = "MotorDriver";

MotorDriver::MotorDriver(const Config& config) 
    : config_(config) {}

MotorDriver::~MotorDriver() {}

esp_err_t MotorDriver::init() {
    // 1. Enable-Pins konfigurieren und sofort auf LOW (gesperrt) halten
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << config_.pin_r_en) | (1ULL << config_.pin_l_en);
    io_conf.pull_down_en = GPIO_PULLDOWN_ENABLE; // schwacher Schutz gegen Floating
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    // Treiber zuerst deaktivieren
    gpio_set_level(config_.pin_r_en, 0);
    gpio_set_level(config_.pin_l_en, 0);

    // 1b. PWM-Pins vor LEDC-Setup sauber auf LOW ziehen
    gpio_config_t pwm_conf = {};
    pwm_conf.intr_type = GPIO_INTR_DISABLE;
    pwm_conf.mode = GPIO_MODE_OUTPUT;
    pwm_conf.pin_bit_mask = (1ULL << config_.pin_rpwm) | (1ULL << config_.pin_lpwm);
    pwm_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
    pwm_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&pwm_conf));

    gpio_set_level(config_.pin_rpwm, 0);
    gpio_set_level(config_.pin_lpwm, 0);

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

    // Duty explizit auf 0 setzen, solange Treiber noch aus ist
    setPwm(0.0f);

    // 3. Treiber erst jetzt aktivieren (oder auslagern in setEnabled(true) vor Referencing)
    gpio_set_level(config_.pin_r_en, 1);
    gpio_set_level(config_.pin_l_en, 1);

    ESP_LOGI(TAG, "MotorDriver erfolgreich initialisiert.");
    return ESP_OK;
}

esp_err_t MotorDriver::setPwm(float pwm) {
    // Sichern gegen Überschreitung
    if (pwm > 1.0f) pwm = 1.0f;
    if (pwm < -1.0f) pwm = -1.0f;

    // 10-Bit Duty-Cycle: 0 bis 1023
    pwm_duty_ = pwm;
    uint32_t duty = static_cast<uint32_t>(std::abs(pwm) * 1023.0f);

    if (pwm > 0.0f) {
        // Vorwärts
        ledc_set_duty(LEDC_LOW_SPEED_MODE, config_.ch_r, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, config_.ch_r);
        
        ledc_set_duty(LEDC_LOW_SPEED_MODE, config_.ch_l, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, config_.ch_l);
    } else if (pwm < 0.0f) {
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

esp_err_t MotorDriver::setVelocity(const float& target_velocity_deg_s, const float& current_velocity_deg_s)
{
    // Velocity PID Controller
    const float error = target_velocity_deg_s - current_velocity_deg_s;

    integral_error_vel_ += error;
    integral_error_vel_ = std::clamp(integral_error_vel_, -0.5f/ki_vel_, 0.5f/ki_vel_); // Anti-Windup für Integralanteil
    derivative_error_vel_ = error - prev_velocity_error_;
    prev_velocity_error_ = error;

    float pwm_duty = kp_vel_ * error + ki_vel_ * integral_error_vel_ + kd_vel_ * derivative_error_vel_;
    pwm_duty = std::clamp(pwm_duty, -1.0f, 1.0f); // Sicherstellen, dass speed im Bereich [-1.0, 1.0] bleibt

    // Sichern gegen Überschreitung
    if (pwm_duty > 1.0f) pwm_duty = 1.0f;
    if (pwm_duty < -1.0f) pwm_duty = -1.0f;

    // 10-Bit Duty-Cycle: 0 bis 1023
    pwm_duty_ = pwm_duty;
    return setPwm(pwm_duty);
}

esp_err_t MotorDriver::setAngle(const float& target_angle, const float& current_angle, const float& current_velocity_deg_s, const float& max_velocity_deg_s) {
    // Angle P Controller
    const float error = target_angle - current_angle;

    float target_velocity = kp_angle_ * error;
    target_velocity = std::clamp(target_velocity, -max_velocity_deg_s, max_velocity_deg_s);

    return setVelocity(target_velocity, current_velocity_deg_s);
}

esp_err_t MotorDriver::setCurrent(const float& target_current, const float& current) {
    // Current PID COntroller
    const float error = target_current - current; // current has negative sign!
    integral_error_current_ += error;
    integral_error_current_ = std::clamp(integral_error_current_, -0.25f/ki_current_, 0.25f/ki_current_); // Anti-Windup für Integralanteil
    derivative_error_current_ = error - prev_current_error_;
    prev_current_error_ = error;

    float pwm_duty = -(kp_current_ * error + ki_current_ * integral_error_current_ + kd_current_ * derivative_error_current_);
    pwm_duty = std::clamp(pwm_duty, -1.0f, 1.0f); // Sicherstellen, dass speed im Bereich [-1.0, 1.0] bleibt

    // Sichern gegen Überschreitung
    if (pwm_duty > 1.0f) pwm_duty = 1.0f;
    if (pwm_duty < -1.0f) pwm_duty = -1.0f;

    // 10-Bit Duty-Cycle: 0 bis 1023
    pwm_duty_ = pwm_duty;
    return setPwm(pwm_duty);
}

esp_err_t MotorDriver::setTorque(const float& target_torque, const float& current)
{
    const float target_current = -target_torque / motor_constant_;
    return setCurrent(target_current, current);
}

float MotorDriver::getPwmDuty() {
    return pwm_duty_;
}
