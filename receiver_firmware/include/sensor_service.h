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
    void initLDR();
    void init();
    void calibrateGyro();
    void update();
    float getPitch();
    float getRoll();
    bool isLaserHit();
    int getBatteryPercentage();

private:
    FilteredSignal pitchState;
    FilteredSignal rollState;

    float gxOffset, gyOffset, gzOffset;
    float pitch, roll;

    unsigned long lastWake;

    float ambientBaseline;
    bool laserHit;
    int battersPercentage;

    void filterAngle(float newData, FilteredSignal &state);
    void updateMPU();
    void updateLDR();
    void updateBatteryPercentage();
    void resetMPUTime();
    void writeMPURegister(uint8_t MPURRegister, uint8_t value);
    uint8_t readMPURegister(uint8_t MPURegister);
    bool checkAndRecoverMPU();
    float readBatteryVoltage();
    int voltageToPercent2S(float v);
};