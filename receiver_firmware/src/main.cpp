#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include "gpio_config.h"
#include "system_types.h"
#include "input_manager.h"
#include "sensors_service.h"
#include "display_manager.h"
#include "motion_service.h"
#include "telemetry_receiver.h"
#include "cloud_sync.h"

// System Singletons
InputManager      inputMgr;
SensorsService    sensorsSvc;
DisplayManager    displayMgr;
MotionService     motionSvc;
TelemetryReceiver telemetryRx;
CloudSync         cloudSvc;

// Thread-Shared State & Synchronization
TelemetryPacket   sharedTelemetry;
LocalSensorsData  sharedLocalSensors;
ReceiverConfig    sharedConfig;

SemaphoreHandle_t xDataMutex = nullptr;
QueueHandle_t     xButtonQueue = nullptr;

// Task 1: Real-time Kinematics (Core 1, Priority 3 - Highest Realtime)
void TaskKinematics(void* pvParameters) {
    (void)pvParameters;
    for (;;) {
        // TODO: Update sensorsSvc, handle telemetryRx packets, update motionSvc
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Task 2: UI & Display (Core 0, Priority 2 - Human Interaction)
void TaskDisplayUI(void* pvParameters) {
    (void)pvParameters;
    for (;;) {
        // TODO: Poll inputMgr, receive from xButtonQueue, update displayMgr
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

// Task 3: Cloud Telemetry & OTA (Core 0, Priority 1 - Background Network)
void TaskCloudAndOTA(void* pvParameters) {
    (void)pvParameters;
    for (;;) {
        // TODO: Run cloudSvc.process() under mutex lock
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void setup() {
    // TODO: Initialize Serial, sharedConfig, mutex, and queue
    // TODO: Initialize singletons (inputMgr, sensorsSvc, displayMgr, motionSvc, telemetryRx, cloudSvc)
    // TODO: Create TaskKinematics pinned to Core 1 (Priority 3)
    // TODO: Create TaskDisplayUI pinned to Core 0 (Priority 2)
    // TODO: Create TaskCloudAndOTA pinned to Core 0 (Priority 1)
}

void loop() {
    vTaskDelete(NULL);
}