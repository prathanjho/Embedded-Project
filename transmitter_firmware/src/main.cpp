#include <Arduino.h>
#include "gpio_config.h"
#include "system_types.h"
#include "sensors_service.h"
#include "receiver_link.h"
#include "host_link.h"
#include "motion_service.h"

// System Singletons
SensorsService   sensorsSvc;
ReceiverLink     receiverLink;
HostLink         hostLink;
MotionService    motionSvc;

// Thread-Shared State
TransmitterSensorsData sharedTxSensors;
RemoteReceiverData     sharedRxData;
HostVisionCommand      sharedHostCmd;
SemaphoreHandle_t      xDataMutex = nullptr;

// ==========================================
// CORE 0: Host Serial & Receiver Node Comm Links
// ==========================================
void TaskComms(void* pvParameters) {
    (void)pvParameters;
    for (;;) {
        HostVisionCommand incomingHostCmd;
        RemoteReceiverData incomingRxData;

        // Ingest from computer (OpenCV)
        if (hostLink.readHostCommand(incomingHostCmd)) {
            if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                sharedHostCmd = incomingHostCmd;
                xSemaphoreGive(xDataMutex);
            }
        }

        // Ingest from Receiver Node (UART2)
        if (receiverLink.readReceiverData(incomingRxData)) {
            if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                sharedRxData = incomingRxData;
                xSemaphoreGive(xDataMutex);
            }
        }

        // Outbound telemetry stream to computer
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            hostLink.sendTelemetryToHost(sharedTxSensors, sharedRxData, motionSvc.getPan(), motionSvc.getTilt());
            xSemaphoreGive(xDataMutex);
        }

        vTaskDelay(pdMS_TO_TICKS(20)); // 50 Hz comms loop
    }
}

// ==========================================
// CORE 1: High-Speed Sensors & Gimbal Servos
// ==========================================
void TaskSensorsAndMotion(void* pvParameters) {
    (void)pvParameters;
    for (;;) {
        // Read local MPU6050 & TOF400C
        sensorsSvc.update();
        TransmitterSensorsData localTx = sensorsSvc.getLatestReadings();

        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            sharedTxSensors = localTx;

            // Direct laser and servo alignment based on CV lock
            if (sharedHostCmd.target_detected) {
                motionSvc.setTarget(sharedHostCmd.computed_target_angle, 90.0f + localTx.pitch_deg);
                motionSvc.setLaserState(true);
            } else {
                motionSvc.setLaserState(false);
            }

            // Transmit guidance payload to Receiver Node
            TrackingTargetCommand cmd;
            cmd.raw_distance_cm = localTx.tof_distance_mm / 10.0f;
            cmd.horizontal_distance_cm = (localTx.tof_distance_mm / 10.0f) * cosf(localTx.pitch_deg * 0.0174533f);
            cmd.target_angle_deg = motionSvc.getPan();
            cmd.cv_offset_x = sharedHostCmd.cv_offset_x;
            cmd.cv_offset_y = sharedHostCmd.cv_offset_y;
            cmd.is_locked = sharedHostCmd.lock_request;
            receiverLink.sendCommandToReceiver(cmd);

            xSemaphoreGive(xDataMutex);
        }

        motionSvc.update();
        vTaskDelay(pdMS_TO_TICKS(10)); // 100 Hz kinematic loop
    }
}

void setup() {
    xDataMutex = xSemaphoreCreateMutex();

    sensorsSvc.init();
    receiverLink.init();
    hostLink.init();
    motionSvc.init();

    // Core 0: Full-duplex communication pipelines
    xTaskCreatePinnedToCore(
        TaskComms,
        "TaskComms",
        8192,
        NULL,
        1,
        NULL,
        0
    );

    // Core 1: Kinematics, ToF distance, and servo timers
    xTaskCreatePinnedToCore(
        TaskSensorsAndMotion,
        "TaskSensorsMotion",
        4096,
        NULL,
        2,
        NULL,
        1
    );
}

void loop() {
    vTaskDelete(NULL);
}