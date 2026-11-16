#include "host_link.h"

HostLink::HostLink() {
    // Constructor stub
}

void HostLink::init() {
    // TODO: Serial.begin(HOST_UART_BAUD)
}

bool HostLink::verifyChecksum(const uint8_t* buffer, uint16_t len, uint8_t expected) {
    // TODO: Validate checksum on incoming computer packets
    return true;
}

bool HostLink::readHostCommand(HostVisionCommand& cmd) {
    // TODO: Ingest OpenCV commands (cv_offset_x, cv_offset_y, lock_request)
    return false;
}

void HostLink::sendTelemetryToHost(const TransmitterSensorsData& txSensors, 
                                   const RemoteReceiverData& rxSensors,
                                   float currentPan, 
                                   float currentTilt) {
    // TODO: Serialize telemetry data (JSON or binary packet) and write to Serial
}