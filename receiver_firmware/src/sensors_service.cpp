#include "sensors_service.h"

#include <Wire.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// Shared I2C bus guard. Define it in main.cpp (xSemaphoreCreateMutex()) BEFORE
// sensorsSvc.init()/displayMgr.init(), and take it around every Wire use in
// DisplayManager too. If it is nullptr the locking is skipped.
extern SemaphoreHandle_t xI2CMutex;

namespace {

// ---------------- MPU6050 ----------------
constexpr uint8_t MPU_I2C_ADDR     = 0x68;   // 0x69 if AD0 is high
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_WHO_AM_I     = 0x75;

constexpr float ACCEL_LSB_PER_G   = 8192.0f;  // +/-4 g
constexpr float GYRO_LSB_PER_DPS  = 65.5f;    // +/-500 deg/s

constexpr float COMP_ALPHA        = 0.98f;    // gyro weight in complementary filter
constexpr float ACCEL_MAG_MIN_G   = 0.8f;     // ignore accel when not ~1 g (vibration / motion)
constexpr float ACCEL_MAG_MAX_G   = 1.2f;
constexpr float MAX_DT_S          = 0.1f;
constexpr int   GYRO_CAL_SAMPLES  = 200;

// ---------------- Battery ----------------
// Divider ratio = (R1 + R2) / R2. 2.0 assumes 100k/100k. Measure and adjust.
constexpr float    BATTERY_DIVIDER_RATIO = 2.0f;
constexpr float    BATTERY_CAL           = 1.0f;   // fine trim against a multimeter
constexpr int      BATTERY_SAMPLES       = 16;
constexpr uint32_t BATTERY_PERIOD_MS     = 100;
constexpr float    BATTERY_EMA           = 0.1f;

// ---------------- Optical strike ----------------
constexpr bool     LDR_ACTIVE_HIGH   = true;   // true: light raises the ADC reading
constexpr int      LDR_SAMPLES       = 4;
constexpr float    STRIKE_ON_DELTA   = 300.0f; // counts above ambient to trigger
constexpr float    STRIKE_OFF_DELTA  = 150.0f; // hysteresis: must fall below this to release
constexpr uint32_t STRIKE_HOLD_MS    = 500;    // latch so slower consumers (telemetry/cloud) see it
constexpr float    BASELINE_ALPHA    = 0.01f;

// ---------------- Private state (keeps the header untouched) ----------------
// There is exactly one SensorsService in the system, so file-scope state is safe.
struct State {
    // IMU
    uint32_t last_imu_time = 0;        // micros(); 0 = no sample yet
    float    gyro_bias_x = 0, gyro_bias_y = 0, gyro_bias_z = 0;

    // Battery
    bool     battery_seeded = false;
    uint32_t last_battery_ms = 0;

    // Optical strike
    bool     ldr_seeded = false;
    float    ldr_baseline = 0;
    bool     strike_active = false;
    uint32_t strike_hold_until_ms = 0;

    // Snapshot handed to other tasks (written by update(), read by getLatestReadings())
    LocalSensorsData published{};
};

State    S;
portMUX_TYPE publishMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------- Helpers ----------------
struct MpuSample { float ax, ay, az, gx, gy, gz; };  // g and deg/s

// ADC2 does not work while Wi-Fi is active, so only ADC1 pins are allowed.
bool isAdc2Pin(int pin) {
    switch (pin) {
        case 0: case 2: case 4: case 12: case 13:
        case 14: case 15: case 25: case 26: case 27:
            return true;
        default:
            return false;
    }
}

struct I2CLock {
    bool held;
    I2CLock() {
        held = (xI2CMutex == nullptr) ||
               (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(10)) == pdTRUE);
    }
    ~I2CLock() {
        if (held && xI2CMutex != nullptr) xSemaphoreGive(xI2CMutex);
    }
    bool ok() const { return held; }
};

bool mpuWrite(uint8_t reg, uint8_t val) {
    I2CLock lock;
    if (!lock.ok()) return false;
    Wire.beginTransmission(MPU_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t* buf, uint8_t len) {
    I2CLock lock;
    if (!lock.ok()) return false;
    Wire.beginTransmission(MPU_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;   // repeated start
    if (Wire.requestFrom(MPU_I2C_ADDR, len) != len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
    return true;
}

bool mpuReadSample(MpuSample& s) {
    uint8_t b[14];
    if (!mpuRead(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;
    auto i16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
    s.ax = i16(0)  / ACCEL_LSB_PER_G;
    s.ay = i16(2)  / ACCEL_LSB_PER_G;
    s.az = i16(4)  / ACCEL_LSB_PER_G;
    // bytes 6-7 are temperature
    s.gx = i16(8)  / GYRO_LSB_PER_DPS;
    s.gy = i16(10) / GYRO_LSB_PER_DPS;
    s.gz = i16(12) / GYRO_LSB_PER_DPS;
    return true;
}

}  // namespace

// =====================================================================

SensorsService::SensorsService() {
    current_data = LocalSensorsData{};   // zero everything
    S = State{};                         // reset private state and published snapshot
}

bool SensorsService::init() {
    if (isAdc2Pin(PIN_BATTERY_ADC) || isAdc2Pin(PIN_LDR_RECEIVER)) {
        Serial.println("[Sensors] ERROR: battery/LDR pins must be ADC1 (GPIO 32-39); ADC2 breaks with Wi-Fi");
        return false;
    }

    // ADC
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_BATTERY_ADC, ADC_11db);
    analogSetPinAttenuation(PIN_LDR_RECEIVER, ADC_11db);
    pinMode(PIN_BATTERY_ADC, INPUT);
    pinMode(PIN_LDR_RECEIVER, INPUT);

    // I2C (if DisplayManager also calls Wire.begin(), a second call is harmless apart from a log line)
#if defined(PIN_I2C_SDA) && defined(PIN_I2C_SCL)
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
#else
    Wire.begin();
#endif
    Wire.setClock(400000);
    Wire.setTimeOut(20);
    delay(50);

    // Wake MPU6050, clock = PLL from X gyro
    if (!mpuWrite(REG_PWR_MGMT_1, 0x01)) {
        Serial.println("[Sensors] ERROR: MPU6050 not responding");
        return false;
    }
    delay(100);

    uint8_t who = 0;
    if (!mpuRead(REG_WHO_AM_I, &who, 1)) return false;
    Serial.printf("[Sensors] MPU6050 WHO_AM_I = 0x%02X\n", who);   // 0x68 genuine; clones may differ

    bool ok = true;
    ok &= mpuWrite(REG_CONFIG,       0x03);   // DLPF ~44 Hz
    ok &= mpuWrite(REG_GYRO_CONFIG,  0x08);   // +/-500 deg/s
    ok &= mpuWrite(REG_ACCEL_CONFIG, 0x08);   // +/-4 g
    if (!ok) return false;
    delay(50);

    // Gyro bias calibration: keep the board still during boot
    float sx = 0, sy = 0, sz = 0;
    int n = 0;
    for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
        MpuSample s;
        if (mpuReadSample(s)) { sx += s.gx; sy += s.gy; sz += s.gz; n++; }
        delay(3);
    }
    if (n < GYRO_CAL_SAMPLES / 2) {
        Serial.println("[Sensors] ERROR: gyro calibration failed");
        return false;
    }
    S.gyro_bias_x = sx / n;
    S.gyro_bias_y = sy / n;
    S.gyro_bias_z = sz / n;

    S.last_imu_time = 0;   // first updateIMU() seeds the filter from the accelerometer
    return true;
}

void SensorsService::update() {
    updateIMU();
    updateBattery();
    updateOpticalStrike();

    // Publish a consistent snapshot for readers on other cores
    portENTER_CRITICAL(&publishMux);
    S.published = current_data;
    portEXIT_CRITICAL(&publishMux);
}

void SensorsService::updateIMU() {
    MpuSample s;
    if (!mpuReadSample(s)) return;   // keep previous values; bus busy (display flush) or error

    const bool first = (S.last_imu_time == 0);
    const uint32_t now = micros();
    float dt = first ? 0.0f : (now - S.last_imu_time) * 1e-6f;   // unsigned math handles wrap
    S.last_imu_time = (now == 0) ? 1 : now;
    if (dt > MAX_DT_S) dt = MAX_DT_S;

    s.gx -= S.gyro_bias_x;
    s.gy -= S.gyro_bias_y;
    s.gz -= S.gyro_bias_z;

    // Angles from gravity vector
    const float accel_pitch = atan2f(-s.ax, sqrtf(s.ay * s.ay + s.az * s.az)) * RAD_TO_DEG;
    const float accel_roll  = atan2f(s.ay, s.az) * RAD_TO_DEG;
    const float mag = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    const bool accel_ok = (mag > ACCEL_MAG_MIN_G && mag < ACCEL_MAG_MAX_G);

    float pitch = current_data.pitch_deg;
    float roll  = current_data.roll_deg;

    if (first) {
        pitch = accel_pitch;
        roll  = accel_roll;
    } else {
        // Axis mapping assumes X forward, Y left, Z up. Tilt the board and flip signs if needed.
        pitch += s.gy * dt;
        roll  += s.gx * dt;
        if (accel_ok) {
            pitch = COMP_ALPHA * pitch + (1.0f - COMP_ALPHA) * accel_pitch;
            roll  = COMP_ALPHA * roll  + (1.0f - COMP_ALPHA) * accel_roll;
        }
    }

    current_data.pitch_deg = pitch;
    current_data.roll_deg  = roll;
    current_data.accel_x = s.ax;  current_data.accel_y = s.ay;  current_data.accel_z = s.az;
    current_data.gyro_x  = s.gx;  current_data.gyro_y  = s.gy;  current_data.gyro_z  = s.gz;
}

void SensorsService::updateBattery() {
    const uint32_t nowMs = millis();
    if (S.battery_seeded && (nowMs - S.last_battery_ms) < BATTERY_PERIOD_MS) return;
    S.last_battery_ms = nowMs;

    uint32_t acc = 0;
    for (int i = 0; i < BATTERY_SAMPLES; i++) acc += analogReadMilliVolts(PIN_BATTERY_ADC);
    const float v = (acc / (float)BATTERY_SAMPLES) / 1000.0f * BATTERY_DIVIDER_RATIO * BATTERY_CAL;

    if (!S.battery_seeded) {
        current_data.battery_voltage = v;
        S.battery_seeded = true;
    } else {
        current_data.battery_voltage += BATTERY_EMA * (v - current_data.battery_voltage);
    }
}

void SensorsService::updateOpticalStrike() {
    uint32_t acc = 0;
    for (int i = 0; i < LDR_SAMPLES; i++) acc += analogRead(PIN_LDR_RECEIVER);
    const float raw = acc / (float)LDR_SAMPLES;

    if (!S.ldr_seeded) {
        S.ldr_baseline = raw;
        S.ldr_seeded = true;
    }

    const float delta = LDR_ACTIVE_HIGH ? (raw - S.ldr_baseline) : (S.ldr_baseline - raw);
    const uint32_t nowMs = millis();

    if (!S.strike_active) {
        if (delta >= STRIKE_ON_DELTA) {
            S.strike_active = true;
            S.strike_hold_until_ms = nowMs + STRIKE_HOLD_MS;
        } else {
            // Track ambient light only while not struck, so the laser doesn't pull the baseline up
            S.ldr_baseline += BASELINE_ALPHA * (raw - S.ldr_baseline);
        }
    } else {
        if (delta >= STRIKE_OFF_DELTA) {
            S.strike_hold_until_ms = nowMs + STRIKE_HOLD_MS;      // still illuminated
        } else if ((int32_t)(nowMs - S.strike_hold_until_ms) >= 0) {
            S.strike_active = false;                              // released after hold time
        }
    }

    current_data.laser_strike_detected = S.strike_active;
}

LocalSensorsData SensorsService::getLatestReadings() {
    // Thread-safe: returns the last snapshot published by update(), never a half-written struct.
    LocalSensorsData copy;
    portENTER_CRITICAL(&publishMux);
    copy = S.published;
    portEXIT_CRITICAL(&publishMux);
    return copy;
}
