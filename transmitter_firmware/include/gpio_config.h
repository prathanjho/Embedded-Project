#pragma once

// I2C Bus (MPU6050 & TOF400C)
#define PIN_I2C_SDA 14
#define PIN_I2C_SCL 15

#define MPU_ADDRESS 0x68

// Actuators & Outputs
#define PIN_SERVO_PAN 12
#define PIN_SERVO_TILT 13
#define PIN_LASER_DIODE 2
// Servo Setting
#define MIN_US 500
#define MAX_US 2500
#define PWM_FREQUENCY 50
#define PWM_RESOLUTION 16
#define LERP_FACTOR 0.18f
#define MIN_STEP_DEG 1.08f
#define TICK_MS 50

#define SENSOR_BUFFER_SIZE 5

#define TOF_EMA_ALPHA 0.12f

// work in mm
#define DISTANCE_SNAP_THRESHOLD 50
#define DISTANCE_DEADBAND_THRESHOLD 3.5f
#define TOF_OFFSET 20

#define MAX_INVALID_CONTINUOUS 4

#define ANGLE_EMA_ALPHA 0.15
#define ANGLE_DEADBAND_THRESHOLD 0.2

#define X_POINTS_UP true // true = X arrow points UP; false = Y arrow points UP
#define FLIP_TILT false  // Set true if tilting UP gives negative degrees