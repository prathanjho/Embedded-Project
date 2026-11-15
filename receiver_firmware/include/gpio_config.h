#pragma once

// I2C Bus (SSD1306 OLED & MPU6050)
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22

// Screen Dimensions
#define SCREEN_WIDTH            128
#define SCREEN_HEIGHT           64

// Navigation Buttons
#define PIN_BTN_LEFT            26   // ปุ่มที่ 1
#define PIN_BTN_UP              25   // ปุ่มที่ 2
#define PIN_BTN_DOWN            33   // ปุ่มที่ 3
#define PIN_BTN_RIGHT           32   // ปุ่มที่ 4
#define PIN_BTN_ENTER           13
#define PIN_BTN_CANCEL          14

// Servos & Audio
#define PIN_SERVO_PAN           18
#define PIN_SERVO_TILT          19
#define PIN_BUZZER              27

// Analog Power & Optical Feedback
#define PIN_BATTERY_ADC         35
#define PIN_LDR_RECEIVER        34

// Serial Telemetry
#define PIN_UART_RX             16
#define PIN_UART_TX             17
#define TELEMETRY_BAUD          115200