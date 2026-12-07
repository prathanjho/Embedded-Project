#pragma once
#include "gpio_config.h"
#include "system_types.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_camera.h"
#include <algorithm>

struct __attribute__((packed)) VisionFeedbackPacket
{
    uint8_t detected;
    float errXDeg;
    float errYDeg;
    float yawSkew;
};

class CameraStream
{
public:
    CameraStream();
    bool initCamera();
    bool initWifi();
    void init();
    void update();
    bool readTrackingCommand(bool &detected, float &errXDeg, float &errYDeg, float &ywaSkew);

private:
    camera_config_t config;
    WiFiUDP udp;
    unsigned long lastStreamMs = 0;
};