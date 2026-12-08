#ifndef CLOUD_SERVICE_H
#define CLOUD_SERVICE_H

#include <Arduino.h>
#include <WiFi.h>
#include "system_types.h"

struct CloudRecord
{
    float slopeCm;
    float verticalCm;
    float horizontalCm;
    float angleDeg;
    int batteryPct;
    bool sendNotification;
};

class CloudService
{
public:
    CloudService();

    // Call in setup() after WiFi is connected
    void begin(const char *authToken);

    // Call periodically inside taskTelemetry (Core 0)
    void update();

    // Queue a locked measurement (calculates slope, vertical, horizontal, angle)
    void queueMeasurement(const ControlPacket &remote, const LocalSensorsData &local, bool notify = true);

    bool isConnected();
    uint8_t getPendingCount() const { return queueCount; }

private:
    static constexpr uint8_t MAX_QUEUE = 16;
    CloudRecord queue[MAX_QUEUE];
    uint8_t queueHead = 0;
    uint8_t queueTail = 0;
    uint8_t queueCount = 0;

    uint32_t lastReconnectMs = 0;
    uint32_t lastFlushMs = 0;

    bool enqueue(const CloudRecord &rec);
    bool dequeue(CloudRecord &rec);
    void transmitRecord(const CloudRecord &rec);
};

#endif