#pragma once

// I2C Bus (MPU6050 & TOF400C)
#define PIN_I2C_SDA 14
#define PIN_I2C_SCL 15

#define MPU_ADDRESS 0x68

// Actuators & Outputs
#define PIN_SERVO_PAN 13
#define PIN_SERVO_TILT 12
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

#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

#define WIFI_SSID "Prathanjho"
#define WIFI_PASS "qwerty12"
#define LAPTOP_IP "10.109.193.142"
#define UDP_PORT 5005
#define UDP_TELEM_PORT 5007

#define CHUNK_SIZE 1400