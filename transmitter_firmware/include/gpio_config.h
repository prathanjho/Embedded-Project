#pragma once

// I2C Bus (MPU6050 & TOF400C)
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

// Actuators & Outputs
#define PIN_SERVO_PAN 18
#define PIN_SERVO_TILT 19
#define PIN_LASER_DIODE 2   // KY-008 Laser module
#define PIN_BUZZER_ACTIVE 4 // KY-012 Active Buzzer (Digital High/Low)

// Servo Setting
#define MIN_US 500
#define MAX_US 2500
#define PWM_FREQUENCY 50
#define PWM_RESOLUTION 16
#define LERP_FACTOR = 0.18f;
#define MIN_STEP_DEG = 1.08f;

// Communication Link 1: Receiver Node (Hardware UART2)
#define PIN_RX_NODE_UART_RX 16
#define PIN_RX_NODE_UART_TX 17
#define RX_NODE_UART_BAUD 115200

// Communication Link 2: Host Computer (USB-Serial / UART0 default pins GPIO 1 & 3)
#define HOST_UART_BAUD 115200