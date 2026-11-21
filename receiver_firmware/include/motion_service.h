#pragma once
#include <Arduino.h>
#include "gpio_config.h"
#include "system_types.h"

class MotionService {
public:
    MotionService();
    void init();
    
    // Set target angles (with mechanical safety limits)
    void setTarget(float pan_deg, float tilt_deg);
    void resetToHome();
    void holdCurrentPosition();
    
    // Trajectory interpolation
    void update();
    
    // Audio alerts
    void beep(uint16_t freq_hz, uint16_t duration_ms);
    void playLockTone();

private:
    float current_pan, current_tilt;
    float target_pan, target_tilt;
    float init_pan, init_tilt;
    bool is_locked;

    // Added missing private conversion method declaration
    uint32_t degToDuty(float deg);
};