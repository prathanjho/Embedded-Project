#pragma once
#include <Arduino.h>
#include "gpio_config.h"
#include "system_types.h"

class MotionService
{
public:
    struct DegreePosition
    {
        float Pan;
        float Tilt;
    };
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

    bool getLaserState();
    void setLaserState(bool active);

private:
    DegreePosition defaultDegree;
    DegreePosition currentDegree;
    DegreePosition targetDegree;

    unsigned long lastTick;

    bool isLocked;
    bool laserState;

    uint32_t microSecondToDuty(float microSecond);
    float degreeTomicroSecond(float degree);
    float stepAxis(float current, float target) const;
};