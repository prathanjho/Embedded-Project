#include "input_manager.h"

QueueHandle_t InputManager::s_buttonQueue = nullptr;

static const uint32_t DEBOUNCE_MS = 40;
static const uint32_t CANCEL_LOCKOUT_MS = 150;

InputManager::InputManager()
{
    for (int i = 0; i < 5; i++)
    {
        last_debounce_time[i] = 0;
        last_state[i] = HIGH; // INPUT_PULLUP: ไม่กด = HIGH
    }
}

void IRAM_ATTR InputManager::handleCancelISR()
{
    static volatile TickType_t lastTick = 0;
    if (s_buttonQueue == nullptr)
        return;

    TickType_t now = xTaskGetTickCountFromISR();
    if ((now - lastTick) < pdMS_TO_TICKS(CANCEL_LOCKOUT_MS))
        return; // กัน bounce
    lastTick = now;

    ButtonEvent ev = BTN_CANCEL_PRESSED;
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(s_buttonQueue, &ev, &woken);
    if (woken)
        portYIELD_FROM_ISR();
}

void InputManager::init(QueueHandle_t buttonQueue)
{
    s_buttonQueue = buttonQueue;

    for (int i = 0; i < 5; i++)
    {
        pinMode(button_pins[i], INPUT_PULLUP);
        last_state[i] = digitalRead(button_pins[i]);
        last_debounce_time[i] = 0;
    }

    pinMode(PIN_BTN_CANCEL, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_BTN_CANCEL), handleCancelISR, FALLING);
}

ButtonEvent InputManager::pollEvent()
{
    uint32_t now = millis();

    for (int i = 0; i < 5; i++)
    {
        bool reading = digitalRead(button_pins[i]);

        if (reading == LOW && last_state[i] == HIGH &&
            (now - last_debounce_time[i]) > DEBOUNCE_MS)
        {
            last_debounce_time[i] = now;
            last_state[i] = reading;
            return button_events[i]; // 1 การกด = 1 event
        }
        last_state[i] = reading;
    }
    return BTN_NONE;
}