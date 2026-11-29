#pragma once
#include <Arduino.h>
#include "gpio_config.h"
#include "system_types.h"
#include <cmath>
#include <Wire.h>
#include <VL53L1X.h>

class SensorService
{
public:
    struct FilteredSignal
    {
        float smooth = 0.0f;
        float selected = 0.0f;
    };
    SensorService();
    void initTOF();
    void initMPU();
    void init();
    void calibrateGyro();
    bool getTOFState();
    void update();
    float getDistance(DistanceUnit unit);
    float getPitch();
    float getRoll();
    bool isDistanceValid();

private:
    float distanceHistory[SENSOR_BUFFER_SIZE];
    uint32_t distanceHistoryIndex;
    uint32_t distanceHistoryCount;
    bool validDistanceRead;
    FilteredSignal distanceState;
    FilteredSignal pitchState;
    FilteredSignal rollState;
    bool tofState;
    uint32_t invalidContinuosCount;

    float gxOffset, gyOffset, gzOffset;
    float pitch, roll;

    unsigned long lastWake;

    VL53L1X tof;

    float medianFilter(float *currentReadingValue, uint8_t numberOfReadingValue);
    void filterDistance(float newData);
    void filterAngle(float newData, FilteredSignal &state);
    void updateTOF();
    void updateMPU();
    void resetMPUTime();
    void writeMPURegister(uint8_t MPURRegister, uint8_t value);
    uint8_t readMPURegister(uint8_t MPURegister);
    bool checkAndRecoverMPU();
};