#pragma once
#include <Arduino.h>
#include "gpio_config.h"
#include "system_types.h"

class MotionService {
public:
    MotionService();
    void init();

    // Servo Pan/Tilt
    void setTarget(float pan_deg, float tilt_deg);
    void resetToHome();
    void update();
    float getPan() const;
    float getTilt() const;

    // Laser Control (KY-008)
    void setLaserState(bool active);
    void pulseLaser(uint16_t frequency_hz);

    // Active Buzzer (KY-012)
    void buzz(uint16_t duration_ms);

private:
    const uint8_t ch_pan = 0;
    const uint8_t ch_tilt = 1;
    float current_pan, current_tilt;
    float target_pan, target_tilt;

    uint32_t degToDuty(float deg);
};