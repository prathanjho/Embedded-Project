#pragma once
#include <Arduino.h>
#include <HardwareSerial.h>
#include "gpio_config.h"
#include "system_types.h"

class ReceiverLink {
public:
    ReceiverLink();
    void init();
    
    // Inbound: Read pitch, roll, battery, and strike signal from Receiver
    bool readReceiverData(RemoteReceiverData& rxData);

    // Outbound: Send tracking metrics and lock status to Receiver
    void sendCommandToReceiver(const TrackingTargetCommand& cmd);

private:
    HardwareSerial linkSerial;
    bool verifyChecksum(const uint8_t* buffer, uint16_t len, uint8_t expected);
    uint8_t computeChecksum(const uint8_t* buffer, uint16_t len);
};