#include "display_manager.h"
#include <Wire.h>

DisplayManager::DisplayManager() 
    : display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1),
      current_mode(MODE_LOCK_POSITION),
      current_view(VIEW_DESC),
      current_setting(SETTING_SOUND) {
    // Constructor stub
}

bool DisplayManager::init() {
    // TODO: Initialize SSD1306 display over I2C, clear buffer
    return true;
}

void DisplayManager::handleInput(ButtonEvent event, ReceiverConfig& config) {
    // TODO: Handle UP/DOWN/LEFT/RIGHT/ENTER/CANCEL menu state navigation
}

void DisplayManager::render(const TelemetryPacket& remote, 
                            const LocalSensorsData& local, 
                            const ReceiverConfig& config) {
    // TODO: Clear buffer, dispatch draw routine, flush to display
}

void DisplayManager::drawLockScreen(const TelemetryPacket& remote, const ReceiverConfig& config) {
    // TODO: Render lock screen UI
}

void DisplayManager::drawFreeRoamScreen(const TelemetryPacket& remote, const ReceiverConfig& config) {
    // TODO: Render free roam screen UI
}

void DisplayManager::drawSettingsScreen(const LocalSensorsData& local, const ReceiverConfig& config) {
    // TODO: Render settings menu UI
}