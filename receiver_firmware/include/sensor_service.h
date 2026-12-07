#pragma once
#include <Arduino.h>
#include "gpio_config.h"
#include "system_types.h"
#include <cmath>
#include <Wire.h>

class SensorService
{
public:
    struct FilteredSignal
    {
        float smooth = 0.0f;
        float selected = 0.0f;
    };
    SensorService();
    void initMPU();
    void init();
    void calibrateGyro();
    void update();
    float getPitch();
    float getRoll();
    bool isLaserHit();

private:
    FilteredSignal pitchState;
    FilteredSignal rollState;

    float gxOffset, gyOffset, gzOffset;
    float pitch, roll;

    unsigned long lastWake;

    void filterAngle(float newData, FilteredSignal &state);
    void updateMPU();
    void resetMPUTime();
    void writeMPURegister(uint8_t MPURRegister, uint8_t value);
    uint8_t readMPURegister(uint8_t MPURegister);
    bool checkAndRecoverMPU();
};