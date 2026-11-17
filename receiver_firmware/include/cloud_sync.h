#pragma once
#include <WiFi.h>
#include <ArduinoOTA.h>
//#include <BlynkSimpleEsp32.h>
#include "system_types.h"

class CloudSync {
public:
    CloudSync();
    void init(const ReceiverConfig& config);
    
    // Non-blocking loop for Wi-Fi, Store-and-Forward Blynk telemetry, and OTA handling
    void process(const TelemetryPacket& remote, 
                 const LocalSensorsData& local, 
                 const ReceiverConfig& config);

    // E6: OTA update handler
    void handleOTA();

private:
    uint32_t last_publish_ms;
    bool blynk_connected;
    
    // E4: Store-and-Forward circular buffer when cloud is disconnected
    static const uint8_t BUFFER_SIZE = 16;
    TelemetryPacket telemBuffer[BUFFER_SIZE];
    uint8_t buffer_head;
    uint8_t buffer_tail;
    uint8_t buffer_count;

    void pushToBuffer(const TelemetryPacket& packet);
    bool popFromBuffer(TelemetryPacket& packet);
    void flushBufferedData();
};