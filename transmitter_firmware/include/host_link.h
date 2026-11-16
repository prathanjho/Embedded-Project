#pragma once
#include <Arduino.h>
#include "system_types.h"

class HostLink {
public:
    HostLink();
    void init();

    // Inbound: Receive target pixel offsets and lock requests from OpenCV
    bool readHostCommand(HostVisionCommand& cmd);

    // Outbound: Stream sensor and gimbal angles to computer
    void sendTelemetryToHost(const TransmitterSensorsData& txSensors, 
                             const RemoteReceiverData& rxSensors,
                             float currentPan, 
                             float currentTilt);

private:
    bool verifyChecksum(const uint8_t* buffer, uint16_t len, uint8_t expected);
};