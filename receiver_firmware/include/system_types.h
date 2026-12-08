#pragma once
#include <stdint.h>

enum ScreenMode
{
    MODE_LOCK_POSITION,
    MODE_SETTINGS,
    MODE_COUNT
};

enum ViewState
{
    VIEW_DESC,
    VIEW_LIVE_DATA
};

enum SettingItem
{
    SETTING_SOUND,
    SETTING_BATTERY,
    SETTING_METRIC_UNIT,
    SETTING_COUNT
};

enum UnitSystem
{
    UNIT_MM,
    UNIT_CM,
    UNIT_M,
    UNIT_INCH,
    UNIT_FT,
    UNIT_COUNT
};

enum ButtonEvent
{
    BTN_NONE,
    BTN_UP_PRESSED,
    BTN_DOWN_PRESSED,
    BTN_LEFT_PRESSED,
    BTN_RIGHT_PRESSED,
    BTN_ENTER_PRESSED,
    BTN_CANCEL_PRESSED
};

struct __attribute__((packed)) TelemetryPacket
{
    uint8_t cmd;      // 0 = HALT (Reset home), 1 = START_FIXED
    uint8_t unitMode; // 0 = mm, 1 = cm, 2 = inch
    bool motorSweep;  // true = User swept mode
    float pitchDeg;
    bool laserHit;
}; // 8 bytes total

struct __attribute__((packed)) ControlPacket
{
    bool cameraState;
    bool cvDetected;
    bool isPossible;
    float distance;
    float pitchDeg;
    float rollDeg;
    float yawSkew;
    float tiltAngle;
    float panAngle;
};

struct LocalSensorsData
{
    float battery_voltage;
    int battery_percent;
    float pitch_deg;
    float roll_deg;
    bool laser_hit;
};