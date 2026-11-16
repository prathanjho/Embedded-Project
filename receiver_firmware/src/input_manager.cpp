#include "input_manager.h"

QueueHandle_t InputManager::s_buttonQueue = nullptr;

InputManager::InputManager() {
    // TODO: Initialize last_debounce_time and last_state arrays
}

void IRAM_ATTR InputManager::handleCancelISR() {
    // TODO: Send BTN_CANCEL_PRESSED to s_buttonQueue using xQueueSendFromISR
}

void InputManager::init(QueueHandle_t buttonQueue) {
    // TODO: Store buttonQueue pointer
    // TODO: Setup polled buttons with INPUT_PULLUP
    // TODO: Setup PIN_BTN_CANCEL with INPUT_PULLUP and attachInterrupt
}

ButtonEvent InputManager::pollEvent() {
    // TODO: Read polled buttons, perform debounce check, return ButtonEvent
    return BTN_NONE;
}