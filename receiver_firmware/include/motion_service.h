#pragma once
#include <Arduino.h>
#include "gpio_config.h"
#include "system_types.h"

class MotionService
{
    struct DegreePosition
    {
        float Pan;
        float Tilt;
    };

public:
    MotionService();
    void init();

    void resetToHome();
    void holdCurrentPosition();

    // Trajectory interpolation
    void update();

    DegreePosition getCurrentDegree();
    DegreePosition getTargetDegree();
    void setTargetDegree(float panDeg, float tiltDeg);
    void setTargetDegree(DegreePosition target);

    bool getIsLocked();
    void alterLock();

    // Audio alerts
    void beep(uint16_t freq_hz, uint16_t duration_ms);
    void playLockTone();

private:
    DegreePosition defaultDegree;
    DegreePosition currentDegree;
    DegreePosition targetDegree;

    unsigned long lastTick;

    bool isLocked;

    uint32_t microSecondToDuty(float microSecond);
    float degreeTomicroSecond(float degree);
    float stepAxis(float current, float target) const;
};