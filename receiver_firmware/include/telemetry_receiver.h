#pragma once
#include <Arduino.h>
#include <HardwareSerial.h>
#include "gpio_config.h"
#include "system_types.h"

class TelemetryReceiver {
public:
    TelemetryReceiver();
    void init();
    
    // Inbound: Receive packet with ACK/NACK handshake (E4: Reliable communication)
    bool readPacket(TelemetryPacket& packet);

    // Outbound: Send local IMU/Battery readings to Transmitter
    void sendLocalSensors(const LocalSensorsData& local);

private:
    HardwareSerial serialLink;
    bool verifyChecksum(const uint8_t* buffer, uint16_t len, uint8_t expected);
    uint8_t computeChecksum(const uint8_t* buffer, uint16_t len);
};