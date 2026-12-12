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
ContactSwitch switch_right(GPIO_NUM_33, 50);
ContactSwitch switch_left(GPIO_NUM_32, 50);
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
};
LogData log_data{};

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
        ESP_LOGI(TAG, "Logging: Pendelwinkel: %.2f°, Pendelgeschwindigkeit: %.2f°/s, Armwinkel: %.2f°, Armgeschwindigkeit: %.2f°/s, Motorstrom: %.2f A, Motor PWM: %.2f",
                 log_data.angle_pendel.load(),
                 log_data.pendel_speed_deg_s.load(),
                 log_data.angle_arm.load(),
                 log_data.arm_speed_deg_s.load(),
                 log_data.current.load(),
                 log_data.motor_pwm_duty.load());
        vTaskDelay(pdMS_TO_TICKS(100)); // Log alle 10Hz
    }
}

void control_task(void *pvParameters) {
    float speed = 0.0f; // Beispiel: 50% Geschwindigkeit vorwärts
    motor.setVelocity(speed, 0.0f);
    float target_speed_deg_s = 170.0f; // Zielgeschwindigkeit in Grad pro Sekunde
    bool previously_pressed_right = 0;
    bool previously_pressed_left = 0;

    while (1) {
        uint16_t raw_pendel = 0;
        uint16_t raw_arm = 0;
        float speed_deg_s = 0.0f;
        float speed_arm_deg_s = 0.0f;
        const float angle_pendel = encoder_pendel.readAngle(&raw_pendel, &speed_arm_deg_s);
        const float angle_arm = encoder_arm.readAngle(&raw_arm, &speed_deg_s);
        const float current = current_sensor.readCurrent(0);
        log_data.angle_pendel = angle_pendel;
        log_data.pendel_speed_deg_s = speed_arm_deg_s;
        log_data.angle_arm = angle_arm;
        log_data.arm_speed_deg_s = speed_deg_s;
        log_data.current = current;

        if (switch_right.isPressed() && !previously_pressed_right) {
            previously_pressed_right = true;
            previously_pressed_left = false;
            target_speed_deg_s = -target_speed_deg_s; // Richtung umkehren
        }

        if (switch_left.isPressed() && !previously_pressed_left) {
            previously_pressed_left = true;
            previously_pressed_right = false;
            target_speed_deg_s = -target_speed_deg_s; // Richtung umkehren
        }
        motor.setVelocity(target_speed_deg_s, speed_deg_s);
        log_data.motor_pwm_duty = motor.getPwmDuty();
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