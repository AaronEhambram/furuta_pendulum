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
        
        ledc_timer_t timer;      // LEDC Timer (z. B. LEDC_TIMER_0)
        ledc_channel_t ch_r;     // LEDC Channel R (z. B. LEDC_CHANNEL_0)
        ledc_channel_t ch_l;     // LEDC Channel L (z. B. LEDC_CHANNEL_1)
        uint32_t pwm_freq_hz;    // Empfohlen: 5000 bis 20000 Hz
    };

    MotorDriver(const Config& config);
    ~MotorDriver();

    esp_err_t init();
    
    // Setting functions
    esp_err_t setPwm(float pwm);
    esp_err_t setAngle(const float& target_angle, const float& current_angle, const float& current_velocity_deg_s, const float& max_velocity_deg_s);
    esp_err_t setVelocity(const float& target_velocity_deg_s, const float& current_velocity_deg_s);
    esp_err_t setCurrent(const float& target_current, const float& current);
    esp_err_t setTorque(const float& target_torque, const float& current);

    // Getting functions
    float getPwmDuty();

private:
    Config config_;

    // angle P controller
    static constexpr float kp_angle_ = 3.0f; // Proportionaler Faktor

    // velocity PID controller
    float prev_velocity_error_ = 0.0f;
    float integral_error_vel_ = 0.0f;
    float derivative_error_vel_ = 0.0f;
    static constexpr float kp_vel_ = 0.0004f; // Proportionaler Faktor
    static constexpr float ki_vel_ = 0.00002f; // Integraler Faktor
    static constexpr float kd_vel_ = 0.0f; // Derivativer Faktor

    // current PID controller
    float prev_current_error_ = 0.0f;
    float integral_error_current_ = 0.0f;
    float derivative_error_current_ = 0.0f;
    static constexpr float kp_current_ = 0.14f; // Proportionaler Faktor
    static constexpr float ki_current_ = 0.004f; // Integraler Faktor
    static constexpr float kd_current_ = 0.0f; // Derivativer Faktor

    // pwm duty
    float pwm_duty_ = 0.0f;

    // Motor constant
    static constexpr float motor_constant_ = 0.01378778281f;
};