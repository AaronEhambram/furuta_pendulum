#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "as5048a.hpp"
#include "MotorDriver.hpp"
#include "ContactSwitch.hpp"

static const char *TAG = "MAIN";

// Pin-Konfiguration
#define PIN_MISO GPIO_NUM_19
#define PIN_MOSI GPIO_NUM_23
#define PIN_CLK  GPIO_NUM_18
#define PIN_CS   GPIO_NUM_5

// MotorDriver-Konfiguration

// Instanziierung des Sensors
AS5048A encoder(PIN_MISO, PIN_MOSI, PIN_CLK, PIN_CS);
MotorDriver::Config config = {
        .pin_rpwm = GPIO_NUM_25,
        .pin_lpwm = GPIO_NUM_26,
        .pin_r_en = GPIO_NUM_27,
        .pin_l_en = GPIO_NUM_14,
        .pin_r_is = GPIO_NUM_34,
        .pin_l_is = GPIO_NUM_35,
        
        .adc_unit = ADC_UNIT_1,
        .adc_ch_r = ADC_CHANNEL_6, // GPIO34 entspricht ADC1_CH6
        .adc_ch_l = ADC_CHANNEL_7, // GPIO35 entspricht ADC1_CH7
        
        .timer = LEDC_TIMER_0,
        .ch_r = LEDC_CHANNEL_0,
        .ch_l = LEDC_CHANNEL_1,
        .pwm_freq_hz = 10000
    };
ContactSwitch Switch1(GPIO_NUM_33, 50);
ContactSwitch Switch2(GPIO_NUM_32, 50);

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "Starte AS5048A Auslesung...");

    if (encoder.begin() != ESP_OK) {
        ESP_LOGE(TAG, "Sensor Initialisierung fehlgeschlagen!");
        return;
    }

    MotorDriver motor(config);
    motor.init();
    float speed = 0.1f; // Beispiel: 50% Geschwindigkeit vorwärts
    motor.setSpeed(speed);

    Switch1.init();
    Switch2.init();
    ESP_LOGI(TAG, "Kontaktschalter initialisiert.");
    bool previously_pressed1 = 0;
    bool previously_pressed2 = 0;

    while (1) {
        uint16_t raw = 0;
        float speed_deg_s = 0.0f;
        float angle = encoder.readAngle(&raw, &speed_deg_s);

        ESP_LOGI(TAG, "Winkel RAW: %5u | Grad: %6.2f°", raw, angle);
        ESP_LOGI(TAG, "Winkelgeschwindigkeit: %6.2f°/s", speed_deg_s);
        static constexpr float target_speed_deg_s = 100.0f; // Zielgeschwindigkeit in Grad pro Sekunde
        static constexpr float speed_increment = 0.03f; // Geschwindigkeitserhöhung pro Iteration
        if(abs(speed_deg_s) < target_speed_deg_s) {
            speed = speed + (speed<0?-1:1) * speed_increment; // Geschwindigkeit erhöhen
        }
        if(abs(speed_deg_s) > target_speed_deg_s) {
            speed = speed - (speed<0?-1:1) * speed_increment; // Geschwindigkeit verringern
        }
        if(speed > 1.0f) speed = 1.0f;
        if(speed < -1.0f) speed = -1.0f;

        float current = motor.getStreamCurrentAmperes();
        //ESP_LOGI("MAIN", "Aktueller Motorstrom: %.2f A", current);

        if (Switch1.isPressed() && !previously_pressed1) {
            previously_pressed1 = true;
            previously_pressed2 = false;
            speed = -speed; // Richtung umkehren
            ESP_LOGI(TAG, "Kontaktschalter 1 gedrückt!");
        }

        if (Switch2.isPressed() && !previously_pressed2) {
            previously_pressed2 = true;
            previously_pressed1 = false;
            speed = -speed; // Richtung umkehren
            ESP_LOGI(TAG, "Kontaktschalter 2 gedrückt!");
        }
        motor.setSpeed(speed);
        vTaskDelay(pdMS_TO_TICKS(100)); // 10 Hz Intervall
    }
}