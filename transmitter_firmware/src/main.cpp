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

int numberOfPanTransmitterLeft = 18;
int numberOfTiltTransmitterLeft = 8;
int numberOfTiltReceiverLeft = 6;
int numberOfPanReceiverLeft = 18;

uint32_t settleUntilMs = 0;

struct SearchPoint
{
    float txPan;
    float txTilt;
    float rxPan;
    float rxTilt;
};

// 3 RX headings (90°, 45°, 135°) x 12 wide-FOV TX serpentine points = 36 steps (~10 sec max)
const float TX_PAN_STOPS[] = {20.0f, 65.0f, 115.0f, 160.0f};       // 45-50° spacing fits 62.2° H-FOV
const float TX_TILT_STOPS[] = {15.0f, 45.0f, 75.0f};               // 30° spacing fits 48.8° V-FOV
const float RX_PAN_STOPS[] = {30.f, 60.0f, 90.0f, 120.0f, 150.0f}; // Center first, then left/right
int searchStepIdx = 0;
constexpr int TOTAL_SEARCH_STEPS = 4 * 3 * 3; // 36 steps total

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

    numberOfPanTransmitterLeft = 18;
    numberOfTiltTransmitterLeft = 8;
    numberOfTiltReceiverLeft = 6;
    numberOfPanReceiverLeft = 18;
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
    motion.setLaserState(true);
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
    cameraStream.update();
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

        if (cameraStream.readTrackingCommand(detected, errXDeg, errYDeg, yawSkew))
        {
            if (detected)
            {
                lastDetected = true;
            }
            else if (!lastDetected)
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

                    // Serpentine (zig-zag) pan order so servo never jumps 160° -> 20° in one step
                    if (tiltIdx % 2 == 1)
                        panIdx = 3 - panIdx;

                    panAngleTransmitter = TX_PAN_STOPS[panIdx];
                    tiltAngleTransmitter = TX_TILT_STOPS[tiltIdx];
                    panAngleReceiver = RX_PAN_STOPS[rxIdx];
                    tiltAngleReceiver = 30.0f; // Keep receiver level (30°) so camera sees the plate clearly

                    searchStepIdx = (searchStepIdx + 1) % TOTAL_SEARCH_STEPS;

                    // Give extra settle time (450 ms) only when the receiver rotates to a new heading
                    settleUntilMs = millis() + ((rem == 0) ? 450 : 220);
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
    txCtrl.cvDetected = lastDetected;
    txCtrl.isPossible = (numberOfTiltReceiverLeft + numberOfPanReceiverLeft > 0);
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