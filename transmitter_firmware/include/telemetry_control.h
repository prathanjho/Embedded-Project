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

    void setTxData(const ControlPacket &data);

    void updateTelemetry();

    bool isConnected(uint32_t timeoutMs = 500) const;
    TelemetryPacket getRxData() const;

private:
    WiFiUDP telemUdp;
    IPAddress receiverIp;
    bool hasReceiverIp;
    unsigned long lastRxMs;
    unsigned long lastTxMs;

    SemaphoreHandle_t txMutex;
    SemaphoreHandle_t rxMutex;

    ControlPacket txData{};
    TelemetryPacket rxData{};
};