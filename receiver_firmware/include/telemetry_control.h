#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "gpio_config.h"
#include "system_types.h"

class TelemetryControl
{
public:
    TelemetryControl();
    bool begin();

    void setTxData(const TelemetryPacket &data);

    void updateTelemetry();

    bool isConnected(uint32_t timeoutMs = 500) const;
    ControlPacket getRxData() const;

private:
    WiFiUDP telemUdp;
    IPAddress peerIp;
    uint16_t peerPort;
    bool hasPeer;
    unsigned long lastRxMs;
    unsigned long lastTxMs;

    SemaphoreHandle_t txMutex;
    SemaphoreHandle_t rxMutex;

    TelemetryPacket txData{};
    ControlPacket rxData{};
};