// Bench test for the receiver MotionService (2 servos + passive buzzer).
// Serial commands:  1 = pan 45/135 toggle   2 = tilt 60/120 toggle   h = hold (lock)
//                   r = reset home          b = beep                 l = lock tone
//                   s = start/stop auto sweep
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "gpio_config.h"
#include "system_types.h"
#include "motion_service.h"

MotionService motionSvc;

static float panTarget = 90, tiltTarget = 90;
static bool  sweep = true;

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.printf("\n=== MotionService bench test ===\nservo pan pin=%d tilt pin=%d buzzer pin=%d\n",
                  PIN_SERVO_PAN, PIN_SERVO_TILT, PIN_BUZZER);
    Serial.println("Servos jump to 90 deg now. Commands: 1 2 h r b l s");
    motionSvc.init();
    motionSvc.beep(1500, 100);
}

void loop() {
    static TickType_t lastWake = xTaskGetTickCount();
    static uint32_t lastPrint = 0, lastSweep = 0;
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));   // 100 Hz like the Kinematics task

    while (Serial.available()) {
        switch (Serial.read()) {
            case '1': panTarget  = (panTarget  < 90) ? 135 : 45;  motionSvc.setTarget(panTarget, tiltTarget); sweep = false; break;
            case '2': tiltTarget = (tiltTarget < 90) ? 120 : 60;  motionSvc.setTarget(panTarget, tiltTarget); sweep = false; break;
            case 'h': motionSvc.holdCurrentPosition(); motionSvc.playLockTone(); sweep = false; break;
            case 'r': motionSvc.resetToHome(); panTarget = tiltTarget = 90; sweep = false; break;
            case 'b': motionSvc.beep(2000, 150); break;
            case 'l': motionSvc.playLockTone(); break;
            case 's': sweep = !sweep; break;
        }
    }

    const uint32_t now = millis();
    if (sweep && now - lastSweep >= 3000) {
        lastSweep = now;
        static bool flip = false; flip = !flip;
        panTarget  = flip ? 135 : 45;
        tiltTarget = flip ? 120 : 60;
        motionSvc.setTarget(panTarget, tiltTarget);
        Serial.printf("target pan=%.0f tilt=%.0f\n", panTarget, tiltTarget);
    }

    motionSvc.update();

    if (now - lastPrint >= 250) {
        lastPrint = now;
        Serial.printf("target %.0f/%.0f\n", panTarget, tiltTarget);
    }
}