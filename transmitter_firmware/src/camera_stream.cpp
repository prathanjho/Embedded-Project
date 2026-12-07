#include "camera_stream.h"

CameraStream::CameraStream() {}

bool CameraStream::initCamera()
{
    config.ledc_channel = LEDC_CHANNEL_7;
    config.ledc_timer = LEDC_TIMER_3;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;

    // 10 MHz XCLK doubles the sensor's physical light integration window per frame
    config.xclk_freq_hz = 10000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 14;
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;

    if (esp_camera_init(&config) != ESP_OK)
        return false;

    sensor_t *s = esp_camera_sensor_get();
    if (s != nullptr)
    {
        // 1. Upright orientation
        s->set_vflip(s, 0);
        s->set_hmirror(s, 1);

        // Manual shutter + clean gain (+30% exposure boost without pixelation)
        s->set_exposure_ctrl(s, 0);
        s->set_gain_ctrl(s, 0);
        s->set_aec_value(s, 850); // Increased ~30% from 650 (range 0..1200)
        s->set_agc_gain(s, 8);    // Clean low gain (range 0..30; keep <= 10 to avoid noise)

        // Keep tone curves neutral so edges stay sharp
        s->set_brightness(s, 0);
        s->set_contrast(s, 0);
        s->set_lenc(s, 1);
        s->set_whitebal(s, 1);
        s->set_awb_gain(s, 1);
    }

    return true;
}

bool CameraStream::initWifi()
{
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    WiFi.setSleep(false);

    int countTried = 0;
    Serial.print("Connecting to Wi-Fi");
    while (WiFi.status() != WL_CONNECTED)
    {
        delay(250);
        Serial.print(".");
        countTried++;
        if (countTried >= 100)
            return false;
    }
    return true;
}

void CameraStream::init()
{
    if (!initCamera())
    {
        Serial.println("Camera init failed!!");
        return;
    }
    Serial.println("Camera init successful");

    if (!initWifi())
    {
        Serial.println("Connected to Wi-Fi failed!!");
        return;
    }
    Serial.printf("\nConnected! ESP32-CAM IP: %s\n", WiFi.localIP().toString().c_str());

    udp.begin(UDP_PORT);
}

void CameraStream::update()
{
    unsigned long now = millis();
    if (now - lastStreamMs < 55)
        return;
    lastStreamMs = now;

    static uint8_t frameId = 0;
    camera_fb_t *feedback = esp_camera_fb_get();
    if (!feedback)
        return;

    uint8_t totalChunks = (feedback->len + CHUNK_SIZE - 1) / CHUNK_SIZE;

    for (uint8_t i = 0; i < totalChunks; i++)
    {
        size_t offset = i * CHUNK_SIZE;
        size_t len = min<size_t>(CHUNK_SIZE, feedback->len - offset);

        uint8_t header[4] = {frameId, i, totalChunks, 0};

        udp.beginPacket(LAPTOP_IP, UDP_PORT);
        udp.write(header, 4);
        udp.write(feedback->buf + offset, len);
        udp.endPacket();
        delayMicroseconds(500);
    }

    frameId++;
    esp_camera_fb_return(feedback);
}

bool CameraStream::readTrackingCommand(bool &detected, float &errXDeg, float &errYDeg, float &yawSkew)
{
    bool gotValid = false;
    int packetSize;
    while ((packetSize = udp.parsePacket()) > 0)
    {
        if (packetSize == sizeof(VisionFeedbackPacket))
        {
            VisionFeedbackPacket pkt;
            udp.read((uint8_t *)&pkt, sizeof(pkt));
            detected = (pkt.detected != 0);
            errXDeg = pkt.errXDeg;
            errYDeg = pkt.errYDeg;
            yawSkew = pkt.yawSkew;
            gotValid = true;
        }
        else
        {
            udp.flush();
        }
    }
    return gotValid;
}