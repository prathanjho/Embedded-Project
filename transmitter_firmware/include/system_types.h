#pragma once
#include <stdint.h>

// Data ingested from the Receiver Node
struct RemoteReceiverData
{
    float pitch_deg;
    float roll_deg;
    float battery_voltage;
    bool laser_strike_detected;
    uint32_t last_packet_time;
};

// Data received from the Host Computer (OpenCV)
struct HostVisionCommand
{
    float cv_offset_x;
    float cv_offset_y;
    float computed_target_angle;
    bool target_detected;
    bool lock_request;
    uint32_t timestamp;
};

// Transmitter onboard sensor readings
struct TransmitterSensorsData
{
    float pitch_deg;
    float roll_deg;
    float accel_x, accel_y, accel_z;
    float gyro_x, gyro_y, gyro_z;
    float tof_distance_mm;
    bool tof_valid;
};

// Outbound target alignment payload sent to Receiver Node
struct TrackingTargetCommand
{
    float raw_distance_cm;
    float horizontal_distance_cm;
    float target_angle_deg;
    float cv_offset_x;
    float cv_offset_y;
    bool is_locked;
};

enum class DistanceUnit
{
    CM,
    MM,
    INCH,
};

struct __attribute__((packed)) TelemetryPacket
{
    uint8_t cmd;      // 0 = HALT (Reset home), 1 = START_FIXED, 2 = START_FREE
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