// Standalone test for SensorsService (receiver node sensors).
// Build with -DSKIP_ADC2_CHECK on an ESP32-CAM, or without it on a DevKit with ADC1 pins.

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

#include "gpio_config.h"
#include "system_types.h"
#include "sensors_service.h"

// Required by sensors_service.cpp. In the full firmware this is defined in main.cpp
// and shared with DisplayManager.
SemaphoreHandle_t xI2CMutex = nullptr;

SensorsService sensorsSvc;

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== SensorsService test ===");
    Serial.println("Keep the board STILL for ~1 s (gyro calibration)...");

    xI2CMutex = xSemaphoreCreateMutex();

    if (!sensorsSvc.init()) {
        Serial.println("SensorsService init FAILED (see message above)");
        while (true) delay(1000);
    }
    Serial.println("Init OK. Columns: pitch roll | ax ay az |a| | gx gy gz | Vbat | strike | ldrRaw battMv | Hz maxUs");
}

void loop() {
    static TickType_t lastWake = xTaskGetTickCount();
    static uint32_t calls = 0, maxUs = 0, lastPrint = 0, lastRateCalc = 0;
    static float hz = 0;

    // 100 Hz, same cadence as the Kinematics task
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));

    const uint32_t t0 = micros();
    sensorsSvc.update();
    const uint32_t dur = micros() - t0;
    if (dur > maxUs) maxUs = dur;
    calls++;

    const uint32_t now = millis();

    if (now - lastRateCalc >= 1000) {
        hz = calls * 1000.0f / (now - lastRateCalc);
        calls = 0;
        lastRateCalc = now;
    }

    if (now - lastPrint >= 200) {
        lastPrint = now;
        const LocalSensorsData d = sensorsSvc.getLatestReadings();
        const float mag = sqrtf(d.accel_x * d.accel_x + d.accel_y * d.accel_y + d.accel_z * d.accel_z);

        // Raw ADC values for calibration (a second read on the same pin is harmless)
        const int ldrRaw = analogRead(PIN_LDR_RECEIVER);
        const int battMv = analogReadMilliVolts(PIN_BATTERY_ADC);

        Serial.printf("%6.1f %6.1f | % .2f % .2f % .2f %.2f | % 6.1f % 6.1f % 6.1f | %.2fV | %d | %4d %4d | %.0fHz %uus\n",
                      d.pitch_deg, d.roll_deg,
                      d.accel_x, d.accel_y, d.accel_z, mag,
                      d.gyro_x, d.gyro_y, d.gyro_z,
                      d.battery_voltage,
                      d.laser_strike_detected ? 1 : 0,
                      ldrRaw, battMv,
                      hz, (unsigned)maxUs);
        maxUs = 0;
    }
}
