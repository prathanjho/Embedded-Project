#define BLYNK_PRINT Serial
#include "secrets.h" // Must define BLYNK_TEMPLATE_ID, BLYNK_TEMPLATE_NAME, BLYNK_AUTH_TOKEN
#include <BlynkSimpleEsp32_SSL.h>
#include "cloud_service.h"
#include <math.h>

CloudService::CloudService() {}

void CloudService::begin(const char *authToken)
{
    // Non-blocking config: uses already-connected WiFi over TLS (port 443)
    Blynk.config(authToken, "blynk.cloud", 443);
    Blynk.connect(3000);
}

bool CloudService::isConnected()
{
    return (WiFi.status() == WL_CONNECTED) && Blynk.connected();
}

bool CloudService::enqueue(const CloudRecord &rec)
{
    if (queueCount >= MAX_QUEUE)
    {
        // Overwrite oldest entry if buffer is full
        queueHead = (queueHead + 1) % MAX_QUEUE;
        queueCount--;
    }
    queue[queueTail] = rec;
    queueTail = (queueTail + 1) % MAX_QUEUE;
    queueCount++;
    return true;
}

bool CloudService::dequeue(CloudRecord &rec)
{
    if (queueCount == 0)
        return false;
    rec = queue[queueHead];
    queueHead = (queueHead + 1) % MAX_QUEUE;
    queueCount--;
    return true;
}

void CloudService::queueMeasurement(const ControlPacket &remote, const LocalSensorsData &local, bool notify)
{
    // remote.distance is in mm -> convert to cm
    float slopeCm = remote.distance / 10.0f;
    float angleDeg = (fabsf(remote.pitchDeg) > 0.05f) ? remote.pitchDeg : local.pitch_deg;
    float rad = angleDeg * (PI / 180.0f);

    CloudRecord rec{};
    rec.slopeCm = slopeCm;
    rec.verticalCm = slopeCm * sinf(rad);
    rec.horizontalCm = slopeCm * cosf(rad);
    rec.angleDeg = angleDeg;
    rec.batteryPct = local.battery_percent;
    rec.sendNotification = notify;

    enqueue(rec);
    Serial.printf("[CLOUD] Queued measurement (pending=%u): Slope=%.1f cm, Angle=%.1f deg\n",
                  queueCount, rec.slopeCm, rec.angleDeg);
}

void CloudService::transmitRecord(const CloudRecord &rec)
{
    // 1. Push raw & computed telemetry to Blynk Dashboard Virtual Pins
    Blynk.virtualWrite(V0, rec.slopeCm);
    Blynk.virtualWrite(V1, rec.verticalCm);
    Blynk.virtualWrite(V2, rec.horizontalCm);
    Blynk.virtualWrite(V3, rec.angleDeg);
    Blynk.virtualWrite(V4, rec.batteryPct);

    // 2. Trigger Blynk Event -> sends Email & Mobile Push notification
    if (rec.sendNotification)
    {
        char msg[128];
        snprintf(msg, sizeof(msg),
                 "Locked! Dist: %.1f cm (H: %.1f, V: %.1f) | Angle: %.1f deg | Batt: %d%%",
                 rec.slopeCm, rec.horizontalCm, rec.verticalCm, rec.angleDeg, rec.batteryPct);
        Blynk.logEvent("measurement_locked", msg);
    }

    Serial.println("[CLOUD] Uploaded to Blynk & triggered notification!");
}

void CloudService::update()
{
    if (WiFi.status() != WL_CONNECTED)
        return;

    if (Blynk.connected())
    {
        Blynk.run();

        // Store-and-forward flush: send 1 queued record every 400ms until empty
        if (queueCount > 0 && (millis() - lastFlushMs >= 400))
        {
            lastFlushMs = millis();
            CloudRecord rec{};
            if (dequeue(rec))
            {
                transmitRecord(rec);
            }
        }
    }
    else if (millis() - lastReconnectMs >= 5000)
    {
        lastReconnectMs = millis();
        Serial.println("[CLOUD] Reconnecting to Blynk TLS...");
        Blynk.connect(1500);
    }
}