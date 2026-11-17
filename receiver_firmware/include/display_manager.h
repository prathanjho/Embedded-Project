#pragma once
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include "gpio_config.h"
#include "system_types.h"

class DisplayManager {
public:
    DisplayManager();
    bool init();
    void handleInput(ButtonEvent event, ReceiverConfig& config);
    void render(const TelemetryPacket& remote,
                const LocalSensorsData& local,
                const ReceiverConfig& config);

private:
    Adafruit_SH1106G display;
    ScreenMode current_mode;
    ViewState current_view;
    SettingItem current_setting;
    bool editing;               // กำลังแก้ค่าในหน้า Settings
    uint32_t measure_start_ms;  // เวลาที่กด Start

    void drawLockScreen(const TelemetryPacket& remote, const ReceiverConfig& config);
    void drawFreeRoamScreen(const TelemetryPacket& remote, const ReceiverConfig& config);
    void drawSettingsScreen(const LocalSensorsData& local, const ReceiverConfig& config);
};