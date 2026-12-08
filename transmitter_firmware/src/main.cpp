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

constexpr float RX_FIXED_TILT_DEG = 30.0f;

float panAngleTransmitter = 90.0f;
float tiltAngleTransmitter = 30.0f;
float panAngleReceiver = 90.0f;
float tiltAngleReceiver = RX_FIXED_TILT_DEG;

bool processComplete = false;
uint32_t settleUntilMs = 0;

// 8 RX headings x (4 TX pan x 3 TX tilt = 12 TX points) = 96 steps
const float TX_PAN_STOPS[] = {30.0f, 65.0f, 100.0f, 135.0f};                              // 35° spacing fits 62.2° H-FOV
const float TX_TILT_STOPS[] = {30.0f, 55.0f, 80.0f};                                      // Starts at 30° first, 25° spacing covers V-FOV
const float RX_PAN_STOPS[] = {90.0f, 75.0f, 30.0f, 45.0f, 60.0f, 120.0f, 135.0f, 150.0f}; // Center first, then left/right

int searchStepIdx = 0;
constexpr int RX_STOP_COUNT = sizeof(RX_PAN_STOPS) / sizeof(RX_PAN_STOPS[0]);
constexpr int TX_PAN_COUNT = sizeof(TX_PAN_STOPS) / sizeof(TX_PAN_STOPS[0]);    // 4
constexpr int TX_TILT_COUNT = sizeof(TX_TILT_STOPS) / sizeof(TX_TILT_STOPS[0]); // 3
constexpr int TX_GRID_POINTS = TX_PAN_COUNT * TX_TILT_COUNT;                    // 12
constexpr int TOTAL_SEARCH_STEPS = TX_GRID_POINTS * RX_STOP_COUNT;              // 96

constexpr float YAW_SKEW_TOL = 0.06f; // Matches YAW_SKEW_TOLERANCE in dotTracker.py

enum AlignPhase
{
    PHASE_SEARCH = 0,
    PHASE_TX_CENTERING,
    PHASE_RX_ALIGN,
    PHASE_ALIGNED
};

AlignPhase alignPhase = PHASE_SEARCH;
uint8_t alignedStableCount = 0;
uint32_t txAlignCooldownMs = 0;
uint32_t rxStepCooldownMs = 0;
uint32_t rxAlignStartMs = 0;
uint32_t alignSettleUntilMs = 0;

float panAngleTranslate(float panAngle)
{
    while (panAngle < 0.0f)
        panAngle += 180.0f;
    while (panAngle > 180.0f)
        panAngle -= 180.0f;
    return panAngle;
}

float tiltAngleTranslate(float tiltAngle)
{
    const float minDeg = 10.0f;
    const float maxDeg = 90.0f;
    const float span = maxDeg - minDeg;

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
    tiltAngleReceiver = RX_FIXED_TILT_DEG;

    alignPhase = PHASE_SEARCH;
    searchStepIdx = 0;
    alignedStableCount = 0;
    txAlignCooldownMs = 0;
    rxStepCooldownMs = 0;
    rxAlignStartMs = 0;
    alignSettleUntilMs = 0;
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
        motion.holdCurrentPosition(); });

    ArduinoOTA.onError([](ota_error_t error)
                       {
        (void)error;
        otaInProgress = false;
        motion.alterLock();
        motion.setLaserState(true); });

    ArduinoOTA.begin();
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
            Serial.println("[TX] Stopped");
        }
        wasActive = false;
        lastDetected = false;
    }
    else
    {
        if (!wasActive)
        {
            resetSearchState();
            Serial.println("[TX] Started");
        }
        wasActive = true;

        if (rxTelem.laserHit && alignPhase == PHASE_ALIGNED && (millis() >= alignSettleUntilMs) && !processComplete)
        {
            processComplete = true;
            Serial.println("[TX] LOCKED");
        }
    }

    bool laserNeeded = receiverActive && !processComplete;
    motion.setLaserState(laserNeeded);

    static uint32_t lastIdleCamMs = 0;
    bool streamFast = receiverActive && !processComplete;

    if (streamFast)
    {
        cameraStream.update();
    }
    else if (millis() - lastIdleCamMs >= 1000)
    {
        lastIdleCamMs = millis();
        cameraStream.update();
    }

    static uint8_t missCount = 0;

    if (receiverActive && !processComplete && cameraStream.readTrackingCommand(detected, errXDeg, errYDeg, yawSkew))
    {
        if (detected)
        {
            lastDetected = true;
            missCount = 0;

            if (alignPhase == PHASE_SEARCH)
            {
                alignPhase = PHASE_TX_CENTERING;
                alignedStableCount = 0;
                txAlignCooldownMs = millis() + 60;
                Serial.println("[TX] Target found -> PHASE_TX_CENTERING");
            }

            MotionService::DegreePosition cur = motion.getCurrentDegree();
            MotionService::DegreePosition tgt = motion.getTargetDegree();
            bool txSettled = (fabsf(cur.Pan - tgt.Pan) <= (MIN_STEP_DEG + 0.3f)) &&
                             (fabsf(cur.Tilt - tgt.Tilt) <= (MIN_STEP_DEG + 0.3f));
            bool txCentered = txSettled && (fabsf(errXDeg) <= 1.5f) && (fabsf(errYDeg) <= 1.5f);

            if (txSettled && !txCentered && (millis() >= txAlignCooldownMs))
            {
                float gainX = (fabsf(errXDeg) > 6.0f) ? 0.38f : 0.24f;
                float gainY = (fabsf(errYDeg) > 6.0f) ? 0.38f : 0.24f;

                if (fabsf(errXDeg) > 1.5f)
                {
                    float stepX = errXDeg * gainX;
                    if (fabsf(stepX) < 0.6f)
                        stepX = (errXDeg > 0.0f) ? 0.6f : -0.6f;
                    panAngleTransmitter = constrain(panAngleTransmitter - stepX, 0.0f, 180.0f);
                }

                if (fabsf(errYDeg) > 1.5f)
                {
                    float stepY = errYDeg * gainY;
                    if (fabsf(stepY) < 0.6f)
                        stepY = (errYDeg > 0.0f) ? 0.6f : -0.6f;
                    tiltAngleTransmitter = constrain(tiltAngleTransmitter - stepY, 10.0f, 90.0f);
                }

                txAlignCooldownMs = millis() + 65;
            }

            float curDistMm = sensor.isDistanceValid() ? sensor.getDistance(DistanceUnit::MM) : -1.0f;

            switch (alignPhase)
            {
            case PHASE_TX_CENTERING:
                if (txCentered)
                {
                    alignPhase = PHASE_RX_ALIGN;
                    alignedStableCount = 0;
                    rxAlignStartMs = millis();
                    rxStepCooldownMs = millis() + 120;
                    Serial.printf("[TX] Centered -> PHASE_RX_ALIGN (dist=%.1f mm)\n", curDistMm);
                }
                break;

            case PHASE_RX_ALIGN:
                if (txSettled && fabsf(errXDeg) <= 2.5f && fabsf(errYDeg) <= 2.5f)
                {
                    bool yawAligned = (fabsf(yawSkew) <= (YAW_SKEW_TOL * 1.5f));
                    bool yawTimedOut = (millis() - rxAlignStartMs) >= 2500;

                    if (txCentered && (yawAligned || yawTimedOut) && curDistMm > 50.0f)
                    {
                        alignedStableCount++;
                        if (alignedStableCount >= 2)
                        {
                            alignPhase = PHASE_ALIGNED;
                            alignedStableCount = 0;
                            alignSettleUntilMs = millis() + 300;
                            Serial.printf("[TX] Aligned -> PHASE_ALIGNED (dist=%.1f mm, skew=%.3f)\n",
                                          curDistMm, yawSkew);
                        }
                    }
                    else
                    {
                        alignedStableCount = 0;
                        if (millis() >= rxStepCooldownMs && !yawAligned)
                        {
                            float rxPanStep = constrain(yawSkew * 12.0f, -3.0f, 3.0f);
                            if (fabsf(rxPanStep) < 1.0f)
                                rxPanStep = (yawSkew > 0.0f) ? 1.0f : -1.0f;
                            panAngleReceiver = constrain(panAngleReceiver + rxPanStep, 0.0f, 180.0f);
                            rxStepCooldownMs = millis() + 200;
                        }
                    }
                }
                break;

            case PHASE_ALIGNED:
                if (millis() >= alignSettleUntilMs && curDistMm > 50.0f)
                {
                    processComplete = true;
                    Serial.printf("[TX] LOCKED & COMPLETE (dist=%.1f mm)\n", curDistMm);
                }
                break;

            default:
                break;
            }
        }
        else
        {
            uint8_t maxMissAllowed = (alignPhase == PHASE_SEARCH) ? 6 : 25;
            if (lastDetected && (++missCount >= maxMissAllowed))
            {
                lastDetected = false;
                alignPhase = PHASE_SEARCH;
                alignedStableCount = 0;
            }

            if (!lastDetected && alignPhase == PHASE_SEARCH)
            {
                MotionService::DegreePosition cur = motion.getCurrentDegree();
                MotionService::DegreePosition tgt = motion.getTargetDegree();
                bool withinTol = (fabsf(cur.Pan - tgt.Pan) <= (MIN_STEP_DEG + 0.5f)) &&
                                 (fabsf(cur.Tilt - tgt.Tilt) <= (MIN_STEP_DEG + 0.5f));
                bool timedOut = (millis() >= settleUntilMs + 600);

                if ((withinTol || timedOut) && (millis() >= settleUntilMs))
                {
                    int rxIdx = searchStepIdx / TX_GRID_POINTS;
                    int rem = searchStepIdx % TX_GRID_POINTS;
                    int tiltIdx = rem / TX_PAN_COUNT;
                    int panIdx = rem % TX_PAN_COUNT;

                    if (tiltIdx % 2 == 1)
                        panIdx = (TX_PAN_COUNT - 1) - panIdx;

                    panAngleTransmitter = TX_PAN_STOPS[panIdx];
                    tiltAngleTransmitter = TX_TILT_STOPS[tiltIdx];
                    panAngleReceiver = RX_PAN_STOPS[rxIdx];
                    tiltAngleReceiver = RX_FIXED_TILT_DEG;

                    searchStepIdx = (searchStepIdx + 1) % TOTAL_SEARCH_STEPS;
                    settleUntilMs = millis() + ((rem == 0) ? 2000 : 1000);
                }
            }
        }
    }

    float cmdTxPan = lastDetected ? panAngleTransmitter : panAngleTranslate(panAngleTransmitter);
    float cmdTxTilt = lastDetected ? tiltAngleTransmitter : tiltAngleTranslate(tiltAngleTransmitter);
    float cmdRxPan = panAngleTranslate(panAngleReceiver);
    float cmdRxTilt = RX_FIXED_TILT_DEG;

    bool readyToLock = (alignPhase == PHASE_ALIGNED) && (millis() >= alignSettleUntilMs);
    float validDistMm = sensor.isDistanceValid() ? sensor.getDistance(DistanceUnit::MM) : -1.0f;

    ControlPacket txCtrl{};
    txCtrl.cameraState = true;
    txCtrl.cvDetected = lastDetected || readyToLock || processComplete;
    txCtrl.isPossible = lastDetected || readyToLock;
    txCtrl.distance = (lastDetected || readyToLock || processComplete) ? validDistMm : -1.0f;
    txCtrl.pitchDeg = sensor.getPitch();
    txCtrl.rollDeg = sensor.getRoll();
    txCtrl.yawSkew = yawSkew;
    txCtrl.panAngle = cmdRxPan;
    txCtrl.tiltAngle = cmdRxTilt;
    telemCtrl.setTxData(txCtrl);

    motion.setTargetDegree(cmdTxPan, cmdTxTilt);
    motion.update();
}