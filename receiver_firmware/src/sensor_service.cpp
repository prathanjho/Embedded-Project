#include "sensor_service.h"

SensorService::SensorService() : pitchState({0.0f, 0.0f}),
                                 rollState({0.0f, 0.0f}),
                                 gxOffset(0.0f),
                                 gyOffset(0.0f),
                                 gzOffset(0.0f),
                                 pitch(0.0f),
                                 roll(0.0f),
                                 lastWake(0),
                                 ambientBaseline(0.0f),
                                 battersPercentage(0)

{
}

void SensorService::filterAngle(float newData, FilteredSignal &state)
{
    state.smooth = (ANGLE_EMA_ALPHA * newData) + ((1.0f - ANGLE_EMA_ALPHA) * state.smooth);

    if (fabsf(state.smooth - state.selected) >= ANGLE_DEADBAND_THRESHOLD)
        state.selected = state.smooth;
}

void SensorService::writeMPURegister(uint8_t MPURegister, uint8_t value)
{
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(MPURegister);
    Wire.write(value);
    Wire.endTransmission(true);
}

uint8_t SensorService::readMPURegister(uint8_t MPURegister)
{
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(MPURegister);
    if (Wire.endTransmission(true) != 0)
        return 0xFF;
    Wire.requestFrom(MPU_ADDRESS, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0xFF;
}

void SensorService::initMPU()
{

    writeMPURegister(0x6B, 0x80); // Reset device
    delay(50);
    writeMPURegister(0x6B, 0x01); // Wake up & set clock source
    delay(50);
    writeMPURegister(0x1C, 0x00); // Accel config: ±2g
    writeMPURegister(0x1B, 0x00); // Gyro config: ±250 deg/s
    writeMPURegister(0x1A, 0x03); // DLPF config: ~44Hz bandwidth
}

void SensorService::calibrateGyro()
{
    Serial.println("Keep still for 1s to calibrate gyro...");
    long sumGx = 0, sumGy = 0, sumGz = 0;

    for (int i = 0; i < 200; i++)
    {
        Wire.beginTransmission(MPU_ADDRESS);
        Wire.write(0x43);
        Wire.endTransmission(true);
        Wire.requestFrom(MPU_ADDRESS, (uint8_t)6);

        if (Wire.available() == 6)
        {
            sumGx += (int16_t)((Wire.read() << 8) | Wire.read());
            sumGy += (int16_t)((Wire.read() << 8) | Wire.read());
            sumGz += (int16_t)((Wire.read() << 8) | Wire.read());
        }
        delay(5);
    }

    gxOffset = sumGx / 200.0f;
    gyOffset = sumGy / 200.0f;
    gzOffset = sumGz / 200.0f;
}

bool SensorService::checkAndRecoverMPU()
{
    static uint32_t lastRetryMs = 0;
    uint8_t pwr = readMPURegister(0x6B);
    if (pwr == 0xFF || (pwr & 0x40))
    {
        if (millis() - lastRetryMs < 250)
            return false;
        lastRetryMs = millis();
        initMPU();
        resetMPUTime();
        return false;
    }
    return true;
}
void SensorService::updateMPU()
{
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x3B);
    if (Wire.endTransmission(true) != 0)
    {
        return;
    }

    Wire.requestFrom(MPU_ADDRESS, (uint8_t)14);
    if (Wire.available() != 14)
        return;

    int16_t ax = (Wire.read() << 8) | Wire.read();
    int16_t ay = (Wire.read() << 8) | Wire.read();
    int16_t az = (Wire.read() << 8) | Wire.read();
    Wire.read();
    Wire.read(); // Skip temperature
    int16_t gx = (Wire.read() << 8) | Wire.read();
    int16_t gy = (Wire.read() << 8) | Wire.read();
    int16_t gz = (Wire.read() << 8) | Wire.read();

    unsigned long now = micros();
    float dt = (now - lastWake) / 1000000.0;
    lastWake = now;

    float fax = ax / 16384.0;
    float fay = ay / 16384.0;
    float faz = az / 16384.0;

    float fgx = (gx - gxOffset) / 131.0;
    float fgy = (gy - gyOffset) / 131.0;
    float fgz = (gz - gzOffset) / 131.0;

    float accelPitch, accelRoll, gyroPitchRate, gyroRollRate;

    if (X_POINTS_UP)
    {
        accelPitch = atan2(faz, sqrt(fay * fay + fax * fax)) * 180.0 / PI;
        accelRoll = atan2(fay, fax) * 180.0 / PI;
        gyroPitchRate = -fgy;
        gyroRollRate = fgz;
    }
    else
    {
        accelPitch = atan2(faz, sqrt(fax * fax + fay * fay)) * 180.0 / PI;
        accelRoll = atan2(fax, fay) * 180.0 / PI;
        gyroPitchRate = fgx;
        gyroRollRate = fgz;
    }

    if (FLIP_TILT)
    {
        accelPitch = -accelPitch;
        gyroPitchRate = -gyroPitchRate;
    }

    pitch = 0.98 * (pitch + gyroPitchRate * dt) + 0.02 * accelPitch;
    roll = 0.98 * (roll + gyroRollRate * dt) + 0.02 * accelRoll;

    filterAngle(pitch, pitchState);
    filterAngle(roll, rollState);
}

void SensorService::resetMPUTime()
{
    lastWake = micros();
}

void SensorService::initLDR()
{
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    uint32_t sum = 0;
    for (int i = 0; i < 20; i++)
    {
        sum += analogRead(LDR_PIN);
        delay(25);
    }
    ambientBaseline = sum / 20;
}

void SensorService::init()
{

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(100000);
    Wire.setTimeOut(25);

    initMPU();
    calibrateGyro();

    resetMPUTime();

    initLDR();
    updateBatteryPercentage();
}

void SensorService::updateLDR()
{
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++)
    {
        sum += analogRead(LDR_PIN);
    }
    int raw = sum / 8;

    laserHit = (raw > (int)ambientBaseline + 900) || (raw > 2600);

    static uint32_t lastPrintMs = 0;
    if (millis() - lastPrintMs >= 250)
    {
        lastPrintMs = millis();
        Serial.printf("VP (GPIO 36) ADC: %4d | Ambient: %4.0f | Laser Hit: %s\n",
                      raw, ambientBaseline, laserHit ? "YES" : "NO");
    }
}

float SensorService::readBatteryVoltage()
{
    uint32_t sumMv = 0;
    for (int i = 0; i < 16; i++)
    {
        sumMv += analogReadMilliVolts(PIN_BATTERY_ADC);
    }
    float pinVolts = (sumMv / 16.0f) / 1000.0f;
    return pinVolts * DIVIDER_RATIO * CALIBRATION_FACTOR;
}

int SensorService::voltageToPercent2S(float v)
{
    if (v >= 8.40f)
        return 100;
    if (v <= 6.40f)
        return 0;

    constexpr float volts[] = {6.40f, 6.80f, 7.20f, 7.40f, 7.55f, 7.70f, 7.85f, 8.05f, 8.25f, 8.40f};
    constexpr int pcts[] = {0, 5, 15, 25, 40, 55, 70, 85, 95, 100};

    for (int i = 0; i < 9; i++)
    {
        if (v <= volts[i + 1])
        {
            float t = (v - volts[i]) / (volts[i + 1] - volts[i]);
            return pcts[i] + (int)roundf(t * (pcts[i + 1] - pcts[i]));
        }
    }
    return 100;
}

void SensorService::updateBatteryPercentage()
{
    static float smoothVolts = -1.0f;
    float rawVolts = readBatteryVoltage();

    if (rawVolts < 5.0f || rawVolts > 9.0f)
        return;

    if (smoothVolts < 0.0f)
        smoothVolts = rawVolts;
    else
        smoothVolts = (0.15f * rawVolts) + (0.85f * smoothVolts);

    battersPercentage = voltageToPercent2S(smoothVolts);
}

void SensorService::update()
{
    if (checkAndRecoverMPU())
    {
        updateMPU();
    }

    updateLDR();

    static uint32_t lastBatMs = 0;
    if (millis() - lastBatMs >= 1000)
    {
        lastBatMs = millis();
        updateBatteryPercentage();
    }
}

float SensorService::getPitch()
{
    return pitchState.selected;
}

float SensorService::getRoll()
{
    return rollState.selected;
}

bool SensorService::isLaserHit()
{

    return laserHit;
}

int SensorService::getBatteryPercentage()
{
    return battersPercentage;
}