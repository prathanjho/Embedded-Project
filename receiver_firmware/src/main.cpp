#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include "gpio_config.h"
#include "system_types.h"
#include "sensor_service.h"
#include "motion_service.h"
#include "telemetry_control.h"

SensorService sensor;
MotionService motion;
TelemetryControl telemCtrl;

static uint32_t lastTelemMs = 0;

bool isRunning = false;
bool motionSweep = false;
String serialCmd = "";

void handleSerialCommands()
{
    while (Serial.available() > 0)
    {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r')
        {
            serialCmd.trim();
            serialCmd.toLowerCase();

            if (serialCmd == "start")
            {
                isRunning = true;
                motion.resetToHome();
                Serial.println("[RX] START");
            }
            else if (serialCmd == "stop")
            {
                isRunning = false;
                motion.resetToHome();
                Serial.println("[RX] STOP -> Returning to Home (90, 30)");
            }
            else if (serialCmd.length() > 0)
            {
                Serial.println("[RX] Unknown command. Type 'start' or 'stop'");
            }
            serialCmd = "";
        }
        else
        {
            serialCmd += c;
        }
    }
}

void setup()
{
    Serial.begin(115200);

    motion.init();
    sensor.init();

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
    Serial.println("[RX] Ready. Type 'start' or 'stop' in Serial Monitor.");
}

void loop()
{
    handleSerialCommands();
    sensor.update();

    if (millis() - lastTelemMs >= 50)
    {
        lastTelemMs = millis();
        telemCtrl.updateTelemetry();
    }

    float rxPitch = sensor.getPitch();
    ControlPacket rxCtrl = telemCtrl.getRxData();
    bool txConnected = telemCtrl.isConnected(2000);
    bool detectedStatus = txConnected && rxCtrl.cvDetected;
    float panAngle = rxCtrl.panAngle;
    float tiltAngle = rxCtrl.tiltAngle;

    if (txConnected && isRunning)
    {
        if (detectedStatus)
        {
            // Keep isRunning = true so TX stays active, just stop sweeping RX
            if (motionSweep)
            {
                motionSweep = false;
                Serial.println("Dot has been detected!!!");
            }
            motion.setTargetDegree(motion.getCurrentDegree());
        }
        else
        {
            motionSweep = true;
            motion.setTargetDegree(panAngle, tiltAngle);
        }
    }
    else
    {
        motionSweep = false;
    }

    TelemetryPacket txTelem{};
    txTelem.cmd = isRunning ? 1 : 0; // Keep 1 while locked so TX continues fine-centering
    txTelem.unitMode = 1;            // cm
    txTelem.motorSweep = motionSweep;
    txTelem.pitchDeg = rxPitch;
    txTelem.laserHit = sensor.isLaserHit();
    telemCtrl.setTxData(txTelem);

    motion.update();
}