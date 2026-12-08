#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include "gpio_config.h"
#include "system_types.h"
#include "camera_stream.h"
#include "motion_service.h"
#include "sensor_service.h"
#include "telemetry_control.h"

CameraStream cameraStream;
MotionService motion;
SensorService sensor;
TelemetryControl telemCtrl;

volatile bool otaInProgress = false;

float panAngleTransmitter = 90.0f;
float tiltAngleTransmitter = 30.0f;
float panAngleReceiver = 90.0f;
float tiltAngleReceiver = 30.0f;

bool processComplete = false;

uint32_t settleUntilMs = 0;

struct SearchPoint
{
    float txPan;
    float txTilt;
    float rxPan;
    float rxTilt;
};

// 3 RX headings (90°, 45°, 135°) x 12 wide-FOV TX serpentine points = 36 steps (~10 sec max)
const float TX_PAN_STOPS[] = {25.0f, 65.0f, 115.0f, 145.0f};        // 45-50° spacing fits 62.2° H-FOV
const float TX_TILT_STOPS[] = {15.0f, 45.0f, 75.0f};                // 30° spacing fits 48.8° V-FOV
const float RX_PAN_STOPS[] = {90.0f, 30.0f, 60.0f, 120.0f, 150.0f}; // Center first, then left/right
int searchStepIdx = 0;
constexpr int RX_STOP_COUNT = sizeof(RX_PAN_STOPS) / sizeof(RX_PAN_STOPS[0]);
constexpr int TOTAL_SEARCH_STEPS = 4 * 3 * RX_STOP_COUNT;

enum AlignPhase
{
    PHASE_SEARCH = 0,
    PHASE_TX_CENTERING,
    PHASE_RX_PROBE_PLUS,
    PHASE_RX_PROBE_MINUS,
    PHASE_ALIGNED
};

AlignPhase alignPhase = PHASE_SEARCH;
float bestRxPan = 90.0f;
float baselineDistMm = -1.0f;
float probePlusDistMm = -1.0f;
uint32_t phaseTimerMs = 0;

float panAngleTranslate(float panAngle)
{
    while (panAngle < 0.0f)
        panAngle += 180.0f;
    while (panAngle > 180.0f)
        panAngle -= 180.0f;
    return panAngle;
}

float tiltAngleTranslate(float tiltAngle, bool isTransmitter)
{
    float minDeg = isTransmitter ? 10.0f : 0.0f;
    float maxDeg = isTransmitter ? 90.0f : 60.0f;
    float span = maxDeg - minDeg;

    while (tiltAngle < minDeg)
        tiltAngle += span;
    while (tiltAngle > maxDeg)
        tiltAngle -= span;
    return tiltAngle;
}

void resetSearchState()
{
    motion.resetToHome();
    MotionService::DegreePosition home = motion.getTargetDegree();

    panAngleTransmitter = home.Pan;
    tiltAngleTransmitter = home.Tilt;
    panAngleReceiver = home.Pan;
    tiltAngleReceiver = home.Tilt;

    alignPhase = PHASE_SEARCH;
    searchStepIdx = 0;
    processComplete = false;

    settleUntilMs = millis() + 200;
}

void initOTA()
{
    ArduinoOTA.setHostname("esp32cam-tracker");

    ArduinoOTA.onStart([]()
                       {
        otaInProgress = true;
        motion.setLaserState(false);
        motion.holdCurrentPosition();
        Serial.println("\n[OTA] Update started..."); });

    ArduinoOTA.onEnd([]()
                     { Serial.println("\n[OTA] Complete! Rebooting..."); });

    ArduinoOTA.onError([](ota_error_t error)
                       {
        otaInProgress = false;
        motion.alterLock();
        motion.setLaserState(true);
        Serial.printf("[OTA] Error[%u]\n", error); });

    ArduinoOTA.begin();
    Serial.println("[OTA] Ready");
}

void setup()
{
    Serial.begin(115200);

    cameraStream.init();
    WiFi.setSleep(false);

    motion.init();
    motion.setLaserState(false);
    sensor.init();

    telemCtrl.begin();
    initOTA();

    resetSearchState();
}

void loop()
{
    ArduinoOTA.handle();
    if (otaInProgress)
        return;

    sensor.update();
    telemCtrl.updateTelemetry();

    TelemetryPacket rxTelem = telemCtrl.getRxData();
    bool receiverActive = telemCtrl.isConnected(2000) && (rxTelem.cmd != 0);

    bool laserNeeded = receiverActive && !processComplete;
    motion.setLaserState(laserNeeded);

    static uint32_t lastIdleCamMs = 0;
    static bool wasStreamingFast = false;
    bool streamFast = receiverActive && !processComplete;

    if (streamFast)
    {
        if (!wasStreamingFast)
        {
            // Flush 2 old DMA frames when waking up from 1 FPS idle
            cameraStream.update();
            cameraStream.update();
        }
        cameraStream.update();
    }
    else if (millis() - lastIdleCamMs >= 1000)
    {
        // 1 FPS heartbeat keeps OV2640 DMA & Python UDP socket alive (~200 mA saved)
        lastIdleCamMs = millis();
        cameraStream.update();
    }
    wasStreamingFast = streamFast;

    bool detected = false;
    float errXDeg = 0.0f;
    float errYDeg = 0.0f;
    float yawSkew = 0.0f;
    static bool lastDetected = false;
    static bool wasActive = false;

    if (!receiverActive)
    {
        if (wasActive)
        {
            resetSearchState();
            Serial.println("[TX] Stopped -> Reset Home");
        }
        wasActive = false;
        lastDetected = false;
    }
    else
    {
        if (!wasActive)
        {
            resetSearchState();
            Serial.println("[TX] Started -> Searching");
        }
        wasActive = true;
    }

    static uint8_t missCount = 0;

    processComplete = true;
    alignPhase = PHASE_ALIGNED;
    Serial.println("[TX] LASER HIT CONFIRMED -> Process Complete! Holding position.");

    // 2. Only search, center, or probe while processComplete is false
    if (receiverActive && !processComplete && cameraStream.readTrackingCommand(detected, errXDeg, errYDeg, yawSkew))
    {
        if (detected)
        {
            lastDetected = true;
            missCount = 0;

            if (alignPhase == PHASE_SEARCH)
            {
                alignPhase = PHASE_TX_CENTERING;
                bestRxPan = panAngleReceiver;
                Serial.println("[TX] Target locked -> PHASE_TX_CENTERING");
            }

            MotionService::DegreePosition cur = motion.getCurrentDegree();
            MotionService::DegreePosition tgt = motion.getTargetDegree();
            bool txSettled = (fabsf(cur.Pan - tgt.Pan) <= (MIN_STEP_DEG + 0.1f)) &&
                             (fabsf(cur.Tilt - tgt.Tilt) <= (MIN_STEP_DEG + 0.1f));
            bool txCentered = txSettled && (fabsf(errXDeg) <= 0.8f) && (fabsf(errYDeg) <= 0.8f);

            if (txSettled && !txCentered)
            {
                float gainX = (fabsf(errXDeg) > 4.0f) ? 0.35f : 0.18f;
                float gainY = (fabsf(errYDeg) > 4.0f) ? 0.35f : 0.18f;

                if (fabsf(errXDeg) > 0.6f)
                    panAngleTransmitter = constrain(panAngleTransmitter - errXDeg * gainX, 0.0f, 180.0f);
                if (fabsf(errYDeg) > 0.6f)
                    tiltAngleTransmitter = constrain(tiltAngleTransmitter - errYDeg * gainY, 10.0f, 90.0f);
            }

            float curDistMm = sensor.isDistanceValid() ? sensor.getDistance(DistanceUnit::MM) : -1.0f;

            switch (alignPhase)
            {
            case PHASE_TX_CENTERING:
                if (txCentered)
                {
                    if (curDistMm > 50.0f)
                    {
                        alignPhase = PHASE_ALIGNED;
                        Serial.println("[TX] ToF distance valid -> PHASE_ALIGNED");
                    }
                    else
                    {
                        baselineDistMm = curDistMm;
                        bestRxPan = panAngleReceiver;
                        panAngleReceiver = constrain(bestRxPan + 10.0f, 0.0f, 180.0f);
                        phaseTimerMs = millis() + 450;
                        alignPhase = PHASE_RX_PROBE_PLUS;
                        Serial.println("[TX] Probing RX +10 deg");
                    }
                }
                break;

            case PHASE_RX_PROBE_PLUS:
                if (millis() >= phaseTimerMs && txCentered)
                {
                    probePlusDistMm = curDistMm;
                    if (probePlusDistMm > 50.0f)
                    {
                        bestRxPan = panAngleReceiver;
                        alignPhase = PHASE_ALIGNED;
                        Serial.println("[TX] RX +10 deg aligned!");
                    }
                    else
                    {
                        panAngleReceiver = constrain(bestRxPan - 10.0f, 0.0f, 180.0f);
                        phaseTimerMs = millis() + 450;
                        alignPhase = PHASE_RX_PROBE_MINUS;
                        Serial.println("[TX] Probing RX -10 deg");
                    }
                }
                break;

            case PHASE_RX_PROBE_MINUS:
                if (millis() >= phaseTimerMs && txCentered)
                {
                    if (curDistMm > 50.0f)
                        bestRxPan = panAngleReceiver;
                    else
                        panAngleReceiver = bestRxPan;

                    alignPhase = PHASE_ALIGNED;
                    Serial.println("[TX] Holding best RX angle");
                }
                break;

            case PHASE_ALIGNED:
            default:
                break;
            }
        }
        else
        {
            if (lastDetected && (++missCount >= 4))
            {
                lastDetected = false;
                alignPhase = PHASE_SEARCH;
            }

            if (!lastDetected)
            {
                MotionService::DegreePosition cur = motion.getCurrentDegree();
                MotionService::DegreePosition tgt = motion.getTargetDegree();
                bool servoSettled = (fabsf(cur.Pan - tgt.Pan) <= MIN_STEP_DEG) &&
                                    (fabsf(cur.Tilt - tgt.Tilt) <= MIN_STEP_DEG) &&
                                    (millis() >= settleUntilMs);
                if (servoSettled)
                {
                    int rxIdx = searchStepIdx / 12;
                    int rem = searchStepIdx % 12;
                    int tiltIdx = rem / 4;
                    int panIdx = rem % 4;

                    if (tiltIdx % 2 == 1)
                        panIdx = 3 - panIdx;

                    panAngleTransmitter = TX_PAN_STOPS[panIdx];
                    tiltAngleTransmitter = TX_TILT_STOPS[tiltIdx];
                    panAngleReceiver = RX_PAN_STOPS[rxIdx];
                    tiltAngleReceiver = 30.0f;

                    searchStepIdx = (searchStepIdx + 1) % TOTAL_SEARCH_STEPS;
                    settleUntilMs = millis() + ((rem == 0) ? 2000 : 1000);
                }
            }
        }
    }

    float cmdTxPan = lastDetected ? panAngleTransmitter : panAngleTranslate(panAngleTransmitter);
    float cmdTxTilt = lastDetected ? tiltAngleTransmitter : tiltAngleTranslate(tiltAngleTransmitter, true);
    float cmdRxPan = panAngleTranslate(panAngleReceiver);
    float cmdRxTilt = tiltAngleTranslate(tiltAngleReceiver, false);

    ControlPacket txCtrl{};
    txCtrl.cameraState = true;
    txCtrl.cvDetected = lastDetected || processComplete;
    txCtrl.isPossible = true;
    txCtrl.distance = lastDetected ? (sensor.isDistanceValid() ? sensor.getDistance(DistanceUnit::MM) : 1.0f) : -1.0f;
    txCtrl.pitchDeg = sensor.getPitch();
    txCtrl.rollDeg = sensor.getRoll();
    txCtrl.yawSkew = yawSkew;
    txCtrl.panAngle = cmdRxPan;
    txCtrl.tiltAngle = cmdRxTilt;
    telemCtrl.setTxData(txCtrl);

    motion.setTargetDegree(cmdTxPan, cmdTxTilt);
    motion.update();
}