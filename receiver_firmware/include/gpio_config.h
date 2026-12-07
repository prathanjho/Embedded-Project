#pragma once

// I2C Bus (SSD1306 OLED & MPU6050)
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

// Screen Dimensions
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

// Navigation Buttons
#define PIN_BTN_LEFT 26  // ปุ่มที่ 1
#define PIN_BTN_UP 25    // ปุ่มที่ 2
#define PIN_BTN_DOWN 33  // ปุ่มที่ 3
#define PIN_BTN_RIGHT 32 // ปุ่มที่ 4
#define PIN_BTN_ENTER 13
#define PIN_BTN_CANCEL 14

// Servos & Audio
#define PIN_SERVO_PAN 19
#define PIN_SERVO_TILT 18
#define PIN_BUZZER 27

// Servo Setting
#define MIN_US 500
#define MAX_US 2500
#define PWM_FREQUENCY 50
#define PWM_RESOLUTION 16
#define LERP_FACTOR 0.18f
#define MIN_STEP_DEG 1.08f
#define TICK_MS 50

// Analog Power & Optical Feedback
#define PIN_BATTERY_ADC 35
#define LDR_PIN 36

#define DIVIDER_RATIO 5.0f
#define CALIBRATION_FACTOR 1.0f

// Serial Telemetry
#define PIN_UART_RX 16
#define PIN_UART_TX 17
#define TELEMETRY_BAUD 115200

#define MPU_ADDRESS 0x68

#define ANGLE_EMA_ALPHA 0.15
#define ANGLE_DEADBAND_THRESHOLD 0.2

#define X_POINTS_UP true // true = X arrow points UP; false = Y arrow points UP
#define FLIP_TILT false  // Set true if tilting UP gives negative degrees

#define WIFI_SSID "Prathanjho"
#define WIFI_PASS "qwerty12"
#define UDP_TELEM_PORT 5007
