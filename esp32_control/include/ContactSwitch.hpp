#ifndef CONTACT_SWITCH_HPP
#define CONTACT_SWITCH_HPP

#include "driver/gpio.h"
#include "esp_timer.h"

class ContactSwitch {
public:
    /**
     * @brief Konstruktor für den Kontaktschalter.
     * @param gpioNum Der GPIO-Pin an dem der Schalter angeschlossen ist.
     * @param debounceMs Zeit in ms, die das Signal stabil sein muss (Standard: 50ms).
     */
    explicit ContactSwitch(gpio_num_t gpioNum, uint32_t debounceMs = 50);

    /**
     * @brief Initialisiert den GPIO-Pin (muss in app_main aufgerufen werden).
     */
    void init();

    /**
     * @brief Prüft den aktuellen Zustand mit Entprellung.
     * @return true wenn gedrückt (3.3V / HIGH), false wenn unbetätigt (GND / LOW).
     */
    bool isPressed();

private:
    gpio_num_t m_gpioNum;
    uint32_t m_debounceUs;
    
    bool m_currentState;
    bool m_lastRawState;
    int64_t m_lastDebounceTime;
};

#endif // CONTACT_SWITCH_HPP
