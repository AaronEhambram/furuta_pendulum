#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "as5048a.hpp"
#include "mcp3008.hpp"
#include "MotorDriver.hpp"
#include "ContactSwitch.hpp"
#include <atomic>
#include "states.hpp"
#include <math.h>
#include "parameters.hpp"
#include <algorithm>
#include "softap.hpp"

static const char *TAG = "MAIN";

// Pin-Konfiguration
#define PIN_MISO GPIO_NUM_19
#define PIN_MOSI GPIO_NUM_23
#define PIN_CLK  GPIO_NUM_18
#define PIN_CS_PENDEL   GPIO_NUM_5
#define PIN_CS_ARM   GPIO_NUM_4
#define PIN_CS_MOTOR_CURRENT GPIO_NUM_21
MotorDriver::Config config = {
        .pin_rpwm = GPIO_NUM_25,
        .pin_lpwm = GPIO_NUM_26,
        .pin_r_en = GPIO_NUM_27,
        .pin_l_en = GPIO_NUM_13,
        .timer = LEDC_TIMER_0,
        .ch_r = LEDC_CHANNEL_0,
        .ch_l = LEDC_CHANNEL_1,
        .pwm_freq_hz = 5000
    };

// Instanziierung des Sensors
AS5048A encoder_pendel(PIN_MISO, PIN_MOSI, PIN_CLK, PIN_CS_PENDEL);
AS5048A encoder_arm(PIN_MISO, PIN_MOSI, PIN_CLK, PIN_CS_ARM);
ContactSwitch switch_left(GPIO_NUM_33, 50);
ContactSwitch switch_right(GPIO_NUM_32, 50);
MCP3008 current_sensor(PIN_MISO, PIN_MOSI, PIN_CLK, PIN_CS_MOTOR_CURRENT);
MotorDriver motor(config);

// Logging struct
struct LogData {
    std::atomic<float> angle_pendel{};
    std::atomic<float> pendel_speed_deg_s{};
    std::atomic<float> angle_arm{};
    std::atomic<float> arm_speed_deg_s{};
    std::atomic<float> current{};
    std::atomic<float> motor_pwm_duty{};
    std::atomic<State> state{};
    std::atomic<float> optimal_torque{};
};
LogData log_data{};

// Zustandsmaschine
State current_state = State::Referencing;

// Pendel Parameter
Parameters parameters{};

void init() {
    ESP_LOGI(TAG, "Starte AS5048A Auslesung...");
    if (encoder_pendel.begin() != ESP_OK) {
        ESP_LOGE(TAG, "Sensor Initialisierung fehlgeschlagen!");
        return;
    }

    if (encoder_arm.begin() != ESP_OK) {
        ESP_LOGE(TAG, "Sensor Initialisierung fehlgeschlagen!");
        return;
    }

    if (current_sensor.begin() != ESP_OK) {
        ESP_LOGE(TAG, "MCP3008 Initialisierung fehlgeschlagen!");
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    current_sensor.calibrateZeroOffset(0, 5.2f); // Kanal 0, Referenzspannung 5.0V
    ESP_LOGI(TAG, "Stromsensor Kalibrierung abgeschlossen.");

    motor.init();
    ESP_LOGI(TAG, "Motor initialisiert.");

    switch_right.init();
    switch_left.init();
    ESP_LOGI(TAG, "Kontaktschalter initialisiert.");
}

void log_task(void *pvParameters) {
    uint32_t seq = 0;
    while (1) {
        TelemetrySnapshot snap{
            .seq = ++seq,
            .uptime_ms = static_cast<uint32_t>(esp_log_timestamp()),
            .angle_pendel = log_data.angle_pendel.load(),
            .pendel_speed_deg_s = log_data.pendel_speed_deg_s.load(),
            .angle_arm = log_data.angle_arm.load(),
            .arm_speed_deg_s = log_data.arm_speed_deg_s.load(),
            .current = log_data.current.load(),
            .motor_pwm_duty = log_data.motor_pwm_duty.load(),
            .optimal_torque = log_data.optimal_torque.load(),
            .state = log_data.state.load(),
        };
        telemetry_ap::publish(snap);

        ESP_LOGI(TAG, "Logging: Pendelwinkel: %.2f°, Pendelgeschwindigkeit: %.2f°/s, Armwinkel: %.2f°, Armgeschwindigkeit: %.2f°/s, Motorstrom: %.2f A, Motor PWM: %.2f, Zustand: %s, Moment: %.2f",
                 log_data.angle_pendel.load(),
                 log_data.pendel_speed_deg_s.load(),
                 log_data.angle_arm.load(),
                 log_data.arm_speed_deg_s.load(),
                 log_data.current.load(),
                 log_data.motor_pwm_duty.load(),
                 toString(log_data.state.load()),
                 log_data.optimal_torque.load());
        vTaskDelay(pdMS_TO_TICKS(33)); // Log alle 30Hz
    }
}

float right_arm_angle = 0.0f;
float left_arm_angle = 0.0f;
bool pressed_right = false;
bool pressed_left = false;
bool start_position_reached = false;
State run_refrencing(const float& angle_arm, const float& angle_pendel, const float& speed_arm_deg_s, const float& speed_pendel_deg_s) {
    // referenziere Pendel
    if(!encoder_pendel.isReferenced())
    {
        motor.setPwm(0.0f);
        encoder_pendel.setAngleJumpReference(std::nullopt, angle_pendel, speed_pendel_deg_s);
        return State::Referencing;
    }
    // referenziere arm
    if(!pressed_right && !pressed_left && !encoder_arm.isReferenced())
    {
        motor.setVelocity(170.0f, speed_arm_deg_s);
        if (switch_right.isPressed()) {
            pressed_right = true;
            right_arm_angle = angle_arm;
        }
    }
    if(pressed_right && !pressed_left)
    {
        motor.setVelocity(-170.0f, speed_arm_deg_s);
        if (switch_left.isPressed()) {
            pressed_left = true;
            left_arm_angle = angle_arm;
        }
    }
    if(pressed_right && pressed_left && !encoder_arm.isReferenced())
    {
        float mid_angle = (right_arm_angle + left_arm_angle) / 2.0f + 180.0f;
        encoder_arm.setAngleJumpReference(mid_angle, angle_arm, speed_arm_deg_s);
    }

    if(pressed_right && pressed_left && encoder_arm.isReferenced() && encoder_pendel.isReferenced())
    {
        if(start_position_reached)
        {
            motor.setPwm(0.0f);
            return State::SwingUp;
        }
        motor.setAngle(0.0f, angle_arm, speed_arm_deg_s, 170.0f);
        if(fabs(angle_arm) < 5.0f) {
            start_position_reached = true;
        }
    }
    return State::Referencing;
}

State run_swing_up(const float& angle_arm, const float& angle_pendel, const float& speed_arm_deg_s, const float& speed_pendel_deg_s, const float& current)
{
    const float &ma = parameters.arm_mass;
    const float &mp = parameters.pendulum_mass;
    const float &la = parameters.arm_length;
    const float &lp = parameters.pendulum_length;
    const float &g = parameters.gravity;
    const float &J = parameters.center_pillar_inertia;
    const float &M = parameters.pendulum_end_mass;
    const float &b_phi = parameters.arm_viscouse_friction;
    const float &b_theta = parameters.pendulum_viscouse_friction;
    const float &tau_c_phi = parameters.arm_coulomb_friction;
    const float &tau_c_theta = parameters.pendulum_coulomb_friction;

    const float phi = -angle_arm * M_PI / 180.0f;
    const float theta = angle_pendel * M_PI / 180.0f;
    const float phi_dot = -speed_arm_deg_s * M_PI / 180.0f;
    const float theta_dot = speed_pendel_deg_s * M_PI / 180.0f;

    const float phi_min = parameters.arm_angle_min * M_PI / 180.0f;
    const float phi_max = parameters.arm_angle_max * M_PI / 180.0f;

    const float sin_theta = sin(theta);
    const float cos_theta = cos(theta);
    const float sin_sqr_theta = sin_theta * sin_theta;
    const float cos_sqr_theta = cos_theta * cos_theta;

    const float alpha = J + (M + 1.0 / 3.0 * ma + mp) * la * la;
    const float beta = (M + 1.0 / 3.0 * mp) * lp * lp;
    const float gamma = (M + 1.0 / 2.0 * mp) * la * lp;
    const float delta = (M + 1.0 / 2.0 * mp) * g * lp;

    const float Jp = (1.0 / 3.0 * mp + M) * lp * lp;

    const float E = 0.5 * Jp * theta_dot * theta_dot + (0.5 * mp + M) * lp * g * (cos_theta - 1.0);
    const float E_desired = 0.0f * ((0.5f * mp + M) * g * lp);
    const float k = 12.0; // Energy gain
    const float energy_error = E - E_desired;
    float energy_gain = std::clamp(energy_error, -1.0f, 1.0f);
    float phi_dot_dot_desired = k * energy_gain * theta_dot * cos_theta;
    float phi_friction = b_phi * phi_dot + tau_c_phi * (phi_dot > 0 ? 1 : (phi_dot < 0 ? -1 : 0));
    phi_friction = 0.0f;

    if (phi <= phi_min)
    {
        phi_dot_dot_desired = phi_dot_dot_desired < 0 ? 0 : phi_dot_dot_desired; // Prevent further negative acceleration
    }
    else if (phi >= phi_max)
    {
        phi_dot_dot_desired = phi_dot_dot_desired > 0 ? 0 : phi_dot_dot_desired; // Prevent further positive acceleration
    }

    float theta_friction = b_theta * theta_dot + tau_c_theta * (theta_dot > 0 ? 1 : (theta_dot < 0 ? -1 : 0));
    theta_friction = 0.0f;
    float optimal_torque =
        phi_dot_dot_desired * (alpha + beta * sin_sqr_theta - gamma * gamma / beta * cos_sqr_theta) + phi_friction +
        sin_theta * (cos_theta * (gamma * delta / beta + gamma * cos_theta * phi_dot * phi_dot +
                                    2.0 * beta * phi_dot * theta_dot) -
                    gamma * theta_dot * theta_dot) -
        gamma / beta * cos_theta * theta_friction;
    
    optimal_torque = std::clamp(optimal_torque, -parameters.max_motor_torque, parameters.max_motor_torque);
    optimal_torque = -optimal_torque;
    log_data.optimal_torque = optimal_torque;
    motor.setTorque(optimal_torque, current);

    if(fabs(angle_pendel) < parameters.max_balancing_angle && fabs(speed_pendel_deg_s) < 300.0f)
    {
        encoder_pendel.resetVelocityFilter();
        encoder_arm.resetVelocityFilter();
        return State::Balancing;
    }
    return State::SwingUp;
}

State run_balancing(const float& angle_arm, const float& angle_pendel, const float& speed_arm_deg_s, const float& speed_pendel_deg_s, const float& current)
{
    if(fabs(angle_pendel) > parameters.max_balancing_angle)
    {
        return State::SwingUp;
    }
    const float phi = -angle_arm * M_PI / 180.0f;
    const float theta = angle_pendel * M_PI / 180.0f;
    const float phi_dot = -speed_arm_deg_s * M_PI / 180.0f;
    const float theta_dot = speed_pendel_deg_s * M_PI / 180.0f;

    // LQR Controller
    // State vector: [phi, theta, phi_dot, theta_dot]
    float K[4] = { -0.11f, -4.1f, -0.19f, -0.65f };
    float optimal_torque = (K[0] * phi + K[1] * theta + K[2] * phi_dot + K[3] * theta_dot);
    log_data.optimal_torque = optimal_torque;
    motor.setTorque(optimal_torque, current);
    return State::Balancing;
}

void control_task(void *pvParameters) {
    motor.setPwm(0.0f);
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(5); // 5 ms Zykluszeit
    while (1) {
        uint16_t raw_pendel = 0;
        uint16_t raw_arm = 0;
        float speed_pendel_deg_s = 0.0f;
        float speed_arm_deg_s = 0.0f;
        const float angle_pendel = encoder_pendel.readAngle(&raw_pendel, &speed_pendel_deg_s);
        const float angle_arm = encoder_arm.readAngle(&raw_arm, &speed_arm_deg_s);
        const float current = current_sensor.readCurrent(0);
        log_data.angle_pendel = angle_pendel;
        log_data.pendel_speed_deg_s = speed_pendel_deg_s;
        log_data.angle_arm = angle_arm;
        log_data.arm_speed_deg_s = speed_arm_deg_s;
        log_data.current = current;

        switch (current_state) {
            case State::Referencing:
                current_state = run_refrencing(angle_arm, angle_pendel, speed_arm_deg_s, speed_pendel_deg_s);
                break;
            case State::SwingUp:
                current_state = run_swing_up(angle_arm, angle_pendel, speed_arm_deg_s, speed_pendel_deg_s, current);
                break;
            case State::Balancing:
                current_state = run_balancing(angle_arm, angle_pendel, speed_arm_deg_s, speed_pendel_deg_s, current);
                break;
        }
        log_data.motor_pwm_duty = motor.getPwmDuty();
        log_data.state = current_state;
        vTaskDelayUntil(&last_wake_time, period_ticks);
    }
}

extern "C" void app_main(void) {
    init();
    motor.setPwm(0.0f);
    xTaskCreatePinnedToCore(
        control_task,
        "control_task",
        4096,
        NULL,
        5,                    // Priorität (hoch)
        NULL,
        1                     // Core 1 zuordnen
    );

    telemetry_ap::start("Pendel", "");
    xTaskCreatePinnedToCore(
        log_task,
        "log_task",
        6144,
        NULL,
        2,                    // Priorität (niedrig)
        NULL,
        0                     // Core 0 zuordnen
    );
}