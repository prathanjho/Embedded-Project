#pragma once
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include "gpio_config.h"
#include "system_types.h"

struct ReceiverConfig
{
    bool sound_enabled;
    uint8_t volume;
    UnitSystem unit_system;
};

class DisplayManager
{
public:
    DisplayManager();
    bool init();
    void handleInput(ButtonEvent event, ReceiverConfig &config);
    void render(const ControlPacket &remote,
                const LocalSensorsData &local,
                const ReceiverConfig &config);

    // Expose active mode/state so main.cpp can start/stop tracking from the OLED buttons too
    bool isMeasuring() const { return current_mode != MODE_SETTINGS && current_view == VIEW_LIVE_DATA; }
    ScreenMode getMode() const { return current_mode; }
    ViewState getViewState() const { return current_view; }

    // Poll this in main.cpp to trigger Blynk upload when user presses ENTER on locked results
    bool consumeSendRequest()
    {
        bool req = send_requested;
        send_requested = false;
        return req;
    }

private:
    Adafruit_SH1106G display;
    ScreenMode current_mode;
    ViewState current_view;
    SettingItem current_setting;
    bool editing;              // กำลังแก้ค่าในหน้า Settings
    bool data_locked;          // ล็อกข้อมูลสำเร็จแล้ว พร้อมกด Send
    bool data_sent;            // แสดงสถานะ Sent! บนหน้าจอ
    bool send_requested;       // Flag สำหรับ main.cpp เรียกส่งเข้า Blynk
    uint32_t measure_start_ms; // เวลาที่กด Start

    void drawLockScreen(const ControlPacket &remote, const LocalSensorsData &local, const ReceiverConfig &config);
    void drawSettingsScreen(const LocalSensorsData &local, const ReceiverConfig &config);
};