#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include "gpio_config.h"
#include "system_types.h"

class SensorsService {
public:
    SensorsService();
    bool init();
    void update();
    TransmitterSensorsData getLatestReadings();

private:
    TransmitterSensorsData data;
    VL53L1X tofSensor;
    const uint8_t MPU_ADDR = 0x68;
    uint32_t last_imu_time;

    void updateMPU6050();
    void updateTOF();
};