#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "as5048a.hpp"
#include "mcp3008.hpp"
#include "MotorDriver.hpp"
#include "ContactSwitch.hpp"
#include <algorithm>
#include <atomic>
#include "states.hpp"
#include <math.h>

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
        .pin_l_en = GPIO_NUM_14,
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
};
LogData log_data{};

// Zustandsmaschine
State current_state = State::Referencing;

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
    while (1) {
        ESP_LOGI(TAG, "Logging: Pendelwinkel: %.2f°, Pendelgeschwindigkeit: %.2f°/s, Armwinkel: %.2f°, Armgeschwindigkeit: %.2f°/s, Motorstrom: %.2f A, Motor PWM: %.2f, Zustand: %s",
                 log_data.angle_pendel.load(),
                 log_data.pendel_speed_deg_s.load(),
                 log_data.angle_arm.load(),
                 log_data.arm_speed_deg_s.load(),
                 log_data.current.load(),
                 log_data.motor_pwm_duty.load(),
                 toString(log_data.state.load()));
        vTaskDelay(pdMS_TO_TICKS(100)); // Log alle 10Hz
    }
}

float right_arm_angle = 0.0f;
float left_arm_angle = 0.0f;
bool pressed_right = false;
bool pressed_left = false;
bool start_position_reached = false;
State run_refrencing(const float& speed_arm_deg_s, const float& angle_arm) {
    // referenziere Pendel
    if(!encoder_pendel.isReferenced())
    {
        encoder_pendel.setAngleJumpReference();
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
        encoder_arm.setAngleJumpReference(mid_angle);
    }

    if(pressed_right && pressed_left && encoder_arm.isReferenced() && encoder_pendel.isReferenced())
    {
        if(start_position_reached)
        {
            motor.setPwm(0.0f);
            return State::SwingUp;
        }
        motor.setAngle(0.0f, angle_arm, speed_arm_deg_s, 170.0f);
        if(fabs(angle_arm) < 1.0f) {
            start_position_reached = true;
        }
    }
    return State::Referencing;
}

void control_task(void *pvParameters) {
    motor.setPwm(0.0f);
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
                current_state = run_refrencing(speed_arm_deg_s, angle_arm);
                break;
            case State::SwingUp:
                // Logik für Swing-Up
                break;
            case State::Balancing:
                // Logik für Balancing
                break;
        }
        log_data.motor_pwm_duty = motor.getPwmDuty();
        log_data.state = current_state;
    }
}

extern "C" void app_main(void) {
    init();

    xTaskCreatePinnedToCore(
        control_task,
        "control_task",
        4096,
        NULL,
        5,                    // Priorität (hoch)
        NULL,
        1                     // Core 1 zuordnen
    );

    xTaskCreatePinnedToCore(
        log_task,
        "log_task",
        4096,
        NULL,
        2,                    // Priorität (niedrig)
        NULL,
        0                     // Core 0 zuordnen
    );
}