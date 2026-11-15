#pragma once
#include <stdint.h>

enum ScreenMode {
    MODE_LOCK_POSITION,
    MODE_FREE_ROAM,
    MODE_SETTINGS
};

enum ViewState {
    VIEW_DESC,
    VIEW_LIVE_DATA
};

enum SettingItem {
    SETTING_SOUND,
    SETTING_BATTERY,
    SETTING_METRIC_UNIT,
    SETTING_WIFI_CONFIG,
    SETTING_COUNT
};

enum UnitSystem {
    UNIT_MM,
    UNIT_CM,
    UNIT_M,
    UNIT_INCH,
    UNIT_FT,
    UNIT_COUNT
};

enum ButtonEvent {
    BTN_NONE,
    BTN_UP_PRESSED,
    BTN_DOWN_PRESSED,
    BTN_LEFT_PRESSED,
    BTN_RIGHT_PRESSED,
    BTN_ENTER_PRESSED,
    BTN_CANCEL_PRESSED
};

// Inbound packet from Transmitter
struct TelemetryPacket {
    float raw_distance;
    float horizontal_distance;
    float target_angle;
    float cv_offset_x;
    float cv_offset_y;
    bool  is_locked;
    uint32_t timestamp;
};

// Outbound packet to Transmitter & Local Display
struct LocalSensorsData {
    float pitch_deg;
    float roll_deg;
    float accel_x, accel_y, accel_z;
    float gyro_x,  gyro_y,  gyro_z;
    float battery_voltage;
    bool  laser_strike_detected;
};

struct ReceiverConfig {
    bool sound_enabled;
    uint8_t volume;            // 0-10
    UnitSystem unit_system;
    char wifi_ssid[32];
    char wifi_pass[32];
    char blynk_auth[34];
    float home_pan_deg;
    float home_tilt_deg;
};