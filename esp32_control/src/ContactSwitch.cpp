#include "ContactSwitch.hpp"

ContactSwitch::ContactSwitch(gpio_num_t gpioNum, uint32_t debounceMs)
    : m_gpioNum(gpioNum),
      m_debounceUs(debounceMs * 1000), // Umrechnung ms in µs für esp_timer_get_time()
      m_currentState(false),
      m_lastRawState(false),
      m_lastDebounceTime(0) {}

void ContactSwitch::init() {
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = (1ULL << m_gpioNum);
    // Externe Beschaltung liefert GND (low) oder 3.3V (high), Pulls deaktivieren
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    
    gpio_config(&io_conf);

    // Initialen Zustand einlesen
    m_currentState = (gpio_get_level(m_gpioNum) == 1);
    m_lastRawState = m_currentState;
}

bool ContactSwitch::isPressed() {
    bool rawState = (gpio_get_level(m_gpioNum) == 1);
    int64_t now = esp_timer_get_time();

    // Wenn sich das Rohsignal geändert hat, den Entprell-Timer zurücksetzen
    if (rawState != m_lastRawState) {
        m_lastDebounceTime = now;
        m_lastRawState = rawState;
    }

    // Wenn der Zustand länger als m_debounceUs stabil war, übernehmen
    if ((now - m_lastDebounceTime) > m_debounceUs) {
        m_currentState = rawState;
    }

    return m_currentState;
}
