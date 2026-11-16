#pragma once
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "gpio_config.h"
#include "system_types.h"

class DisplayManager {
public:
    DisplayManager();   // <-- Must be here
    bool init();
    void handleInput(ButtonEvent event, ReceiverConfig& config);
    void render(const TelemetryPacket& remote, 
                const LocalSensorsData& local, 
                const ReceiverConfig& config);

private:
    Adafruit_SSD1306 display;
    ScreenMode current_mode;
    ViewState current_view;
    SettingItem current_setting;

    void drawLockScreen(const TelemetryPacket& remote, const ReceiverConfig& config);
    void drawFreeRoamScreen(const TelemetryPacket& remote, const ReceiverConfig& config);
    void drawSettingsScreen(const LocalSensorsData& local, const ReceiverConfig& config);
};