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
ControlPacket lockedMeasurement{};
LocalSensorsData localSensors{};

bool isRunning = false;
bool motionSweep = false;
bool txConnectedState = false;
bool laserHitState = false;
bool hasLockedMeasurement = false;

float convertFromMm(float distMm, uint8_t unitMode, const char *&unitLabel)
{
    switch ((UnitSystem)unitMode)
    {
    case UNIT_MM:
        unitLabel = "mm";
        return distMm;
    case UNIT_M:
        unitLabel = "m";
        return distMm / 1000.0f;
    case UNIT_INCH:
        unitLabel = "in";
        return distMm / 25.4f;
    case UNIT_FT:
        unitLabel = "ft";
        return distMm / 304.8f;
    case UNIT_CM:
    default:
        unitLabel = "cm";
        return distMm / 10.0f;
    }
}
// ---------------------------------------------------------------------------
// Task 1 (Priority 3, Core 1): Buttons + Lock State + OLED UI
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

        // 2. Lock Screen [ENTER] -> start, [CANCEL] -> stop, [ENTER after lock] -> Send
        ControlPacket displayCtrl{};
        LocalSensorsData localCopy{};
        ReceiverConfig cfgCopy{};
        bool triggerBlynkSend = false;

        if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
        {
            bool nowLockActive = (displayMgr.getMode() == MODE_LOCK_POSITION) &&
                                 (displayMgr.getViewState() == VIEW_LIVE_DATA);

            if (!wasLockActive && nowLockActive)
            {
                isRunning = true;
                hasLockedMeasurement = false;
                lockedMeasurement = {};
                motion.resetToHome();
                Serial.println("[RX] LOCK SCREEN START");
            }
            else if (wasLockActive && !nowLockActive)
            {
                isRunning = false;
                motionSweep = false;
                hasLockedMeasurement = false;
                lockedMeasurement = {};
                latestRemoteCtrl = {};
                motion.resetToHome();
                Serial.println("[RX] LOCK SCREEN CANCEL -> STOP (90, 30)");
            }
            wasLockActive = nowLockActive;

            if (displayMgr.consumeSendRequest() && hasLockedMeasurement)
            {
                triggerBlynkSend = true;
            }

            // Show frozen measurement once locked; otherwise show live telemetry
            displayCtrl = hasLockedMeasurement ? lockedMeasurement : latestRemoteCtrl;
            localSensors.laser_hit = hasLockedMeasurement;
            localCopy = localSensors;
            cfgCopy = rxConfig;

            xSemaphoreGive(stateMutex);
        }

        if (triggerBlynkSend)
        {
            // TODO: Push displayCtrl.distance, displayCtrl.pitchDeg, displayCtrl.rollDeg to Blynk
            Serial.printf("[RX] Sending Locked Data -> Dist: %.1f mm | Pitch: %.1f | Roll: %.1f\n",
                          displayCtrl.distance, displayCtrl.pitchDeg, displayCtrl.rollDeg);
        }

        // 3. Render OLED (~20 FPS)
        displayMgr.render(displayCtrl, localCopy, cfgCopy);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ---------------------------------------------------------------------------
// Task 2 (Priority 2, Core 1): Sensors + Servo Tracking
// ---------------------------------------------------------------------------
void taskMotion(void *pvParameters)
{
    (void)pvParameters;
    TickType_t lastWake = xTaskGetTickCount();

    for (;;)
    {
        // Read sensors outside mutex so I2C/ADC never stalls UI or telemetry
        sensor.update();
        bool hitNow = sensor.isLaserHit();
        float rxPitch = sensor.getPitch();
        float rxRoll = sensor.getRoll();
        int batPct = sensor.getBatteryPercentage();

        if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            laserHitState = hitNow;
            localSensors.pitch_deg = rxPitch;
            localSensors.roll_deg = rxRoll;
            // Convert 0-100% back to 6.4V-8.4V if UI_DEMO_MODE is 0
            localSensors.battery_voltage = 6.4f + (batPct / 100.0f) * 2.0f;

            if (txConnectedState && isRunning && !hasLockedMeasurement)
            {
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
    uint8_t validLockCount = 0;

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

            if (!isRunning || hasLockedMeasurement)
            {
                validLockCount = 0;
            }
            else if (rxCtrl.cvDetected && rxCtrl.distance > 50.0f)
            {
                if (validLockCount < 3)
                    validLockCount++;
            }
            else
            {
                validLockCount = 0;
            }

            if (isRunning && (validLockCount >= 3) && !hasLockedMeasurement)
            {
                lockedMeasurement = rxCtrl;
                lockedMeasurement.cvDetected = true;
                hasLockedMeasurement = true;
                validLockCount = 0;
            }

            txTelem.cmd = isRunning ? 1 : 0;
            txTelem.unitMode = (uint8_t)rxConfig.unit_system;
            txTelem.motorSweep = motionSweep;
            txTelem.pitchDeg = localSensors.pitch_deg;
            txTelem.laserHit = hasLockedMeasurement;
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