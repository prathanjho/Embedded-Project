#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "gpio_config.h"
#include "system_types.h"

class InputManager {
public:
    InputManager();
    void init(QueueHandle_t buttonQueue);
    
    // Polled inputs (Up, Down, Left, Right, Enter)
    ButtonEvent pollEvent();

    // Static ISR handler for Cancel / Emergency Stop (E2: Interrupt-driven I/O)
    static void IRAM_ATTR handleCancelISR();

private:
    static QueueHandle_t s_buttonQueue;
    const uint8_t button_pins[5] = {
        PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_LEFT, 
        PIN_BTN_RIGHT, PIN_BTN_ENTER
    };
    const ButtonEvent button_events[5] = {
        BTN_UP_PRESSED, BTN_DOWN_PRESSED, BTN_LEFT_PRESSED, 
        BTN_RIGHT_PRESSED, BTN_ENTER_PRESSED
    };
    uint32_t last_debounce_time[5];
    bool last_state[5];
};