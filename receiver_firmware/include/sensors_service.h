#pragma once
#include <Arduino.h>
#include "gpio_config.h"
#include "system_types.h"

class SensorsService {
public:
    SensorsService();
    bool init();
    
    // Updates MPU6050 complementary filter & reads ADC
    void update();
    
    // Thread-safe data fetcher for display, cloud, and motion control
    LocalSensorsData getLatestReadings();

private:
    LocalSensorsData current_data; // Aligned with implementation
    void updateIMU();
    void updateBattery();
    void updateOpticalStrike();
};