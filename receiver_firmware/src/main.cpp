#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include "gpio_config.h"
#include "system_types.h"
#include "motion_service.h"
#include "telemetry_control.h"
#include "display_manager.h"
#include "input_manager.h"
#include "sensor_service.h"

MotionService motion;
TelemetryControl telemCtrl;
DisplayManager displayMgr;
InputManager inputMgr;
SensorService sensor;

SemaphoreHandle_t stateMutex = nullptr;
QueueHandle_t buttonQueue = nullptr;

ReceiverConfig rxConfig{};
ControlPacket latestRemoteCtrl{};
LocalSensorsData emptyLocal{};

bool isRunning = false;
bool motionSweep = false;
bool txConnectedState = false;

bool laserHitState = false;

// ---------------------------------------------------------------------------
// Task 1 (Priority 3, Core 1): ISR Cancel Queue + Buttons + OLED Lock Screen
// ---------------------------------------------------------------------------
void taskInputUI(void *pvParameters)
{
    (void)pvParameters;
    bool wasLockActive = false;

    for (;;)
    {
        // 1. Handle ISR CANCEL event & polled buttons
        ButtonEvent ev = BTN_NONE;
        while (xQueueReceive(buttonQueue, &ev, 0) == pdTRUE)
        {
            if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
            {
                displayMgr.handleInput(ev, rxConfig);
                xSemaphoreGive(stateMutex);
            }
        }

        ButtonEvent polled = inputMgr.pollEvent();
        if (polled != BTN_NONE)
        {
            if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
            {
                displayMgr.handleInput(polled, rxConfig);
                xSemaphoreGive(stateMutex);
            }
        }

        // 2. Lock Screen [ENTER] -> start, [CANCEL] -> stop
        ControlPacket ctrlCopy{};
        ReceiverConfig cfgCopy{};

        if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
        {
            bool nowLockActive = (displayMgr.getMode() == MODE_LOCK_POSITION) &&
                                 (displayMgr.getViewState() == VIEW_LIVE_DATA);

            if (!wasLockActive && nowLockActive)
            {
                isRunning = true;
                motion.resetToHome();
                Serial.println("[RX] LOCK SCREEN START");
            }
            else if (wasLockActive && !nowLockActive)
            {
                isRunning = false;
                motionSweep = false;
                motion.resetToHome();
                latestRemoteCtrl = {};
                Serial.println("[RX] LOCK SCREEN CANCEL -> STOP (90, 30)");
            }
            wasLockActive = nowLockActive;

            ctrlCopy = latestRemoteCtrl;
            cfgCopy = rxConfig;
            xSemaphoreGive(stateMutex);
        }

        // 3. Render OLED (~20 FPS)
        displayMgr.render(ctrlCopy, emptyLocal, cfgCopy);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ---------------------------------------------------------------------------
// Task 2 (Priority 2, Core 1): Servo Dot-Finding & Tracking Only
// ---------------------------------------------------------------------------
void taskMotion(void *pvParameters)
{
    (void)pvParameters;
    TickType_t lastWake = xTaskGetTickCount();

    for (;;)
    {
        if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            sensor.update();
            bool hitNow = sensor.isLaserHit();
            if (txConnectedState && isRunning)
            {
                // Always follow TX's commanded RX angle (holds steady during TX_CENTERING,
                // and executes ±10° probes during PHASE_RX_PROBE_PLUS / MINUS)
                motionSweep = !latestRemoteCtrl.cvDetected;
                motion.setTargetDegree(latestRemoteCtrl.panAngle, latestRemoteCtrl.tiltAngle);
            }
            else
            {
                motionSweep = false;
            }

            xSemaphoreGive(stateMutex);
        }

        motion.update();
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));
    }
}

// ---------------------------------------------------------------------------
// Task 3 (Priority 1, Core 0): Wi-Fi / UDP Telemetry Exchange
// ---------------------------------------------------------------------------
void taskTelemetry(void *pvParameters)
{
    (void)pvParameters;
    TickType_t lastWake = xTaskGetTickCount();

    for (;;)
    {
        telemCtrl.updateTelemetry();

        ControlPacket rxCtrl = telemCtrl.getRxData();
        bool txConn = telemCtrl.isConnected(2000);

        TelemetryPacket txTelem{};
        if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
        {
            latestRemoteCtrl = rxCtrl;
            txConnectedState = txConn;

            txTelem.cmd = isRunning ? 1 : 0;
            txTelem.unitMode = (uint8_t)rxConfig.unit_system;
            txTelem.motorSweep = motionSweep;
            txTelem.pitchDeg = 0.0f;
            txTelem.laserHit = laserHitState;
            xSemaphoreGive(stateMutex);
        }

        telemCtrl.setTxData(txTelem);
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(50));
    }
}

void setup()
{
    Serial.begin(115200);

    rxConfig.sound_enabled = true;
    rxConfig.volume = 5;
    rxConfig.unit_system = UNIT_CM;

    stateMutex = xSemaphoreCreateMutex();
    buttonQueue = xQueueCreate(10, sizeof(ButtonEvent));

    motion.init();
    sensor.init();
    inputMgr.init(buttonQueue);
    displayMgr.init();

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    WiFi.setSleep(false);

    Serial.print("[RX] Connecting WiFi");
    while (WiFi.status() != WL_CONNECTED)
    {
        delay(250);
        Serial.print(".");
    }
    Serial.printf("\n[RX] WiFi Connected! IP: %s\n", WiFi.localIP().toString().c_str());

    if (MDNS.begin("esp32-receiver"))
    {
        IPAddress txIp = MDNS.queryHost("esp32cam-tracker");
        if (txIp != IPAddress(0, 0, 0, 0))
            Serial.printf("[RX] Resolved esp32cam-tracker.local -> %s\n", txIp.toString().c_str());
    }

    telemCtrl.begin();

    xTaskCreatePinnedToCore(taskInputUI, "TaskInputUI", 4096, nullptr, 3, nullptr, 1);
    xTaskCreatePinnedToCore(taskMotion, "TaskMotion", 4096, nullptr, 2, nullptr, 1);
    xTaskCreatePinnedToCore(taskTelemetry, "TaskTelem", 4096, nullptr, 1, nullptr, 0);

    Serial.println("[RX] RTOS Ready. Press [ENTER] on LOCK screen to start, [CANCEL] to stop.");
}

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}