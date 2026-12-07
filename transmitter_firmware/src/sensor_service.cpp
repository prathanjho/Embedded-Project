#include "sensor_service.h"

SensorService::SensorService() : distanceHistory({0}),
                                 distanceHistoryIndex(0),
                                 distanceHistoryCount(0),
                                 validDistanceRead(false),
                                 distanceState({-1.0f, -1.0f}),
                                 pitchState({0.0f, 0.0f}),
                                 rollState({0.0f, 0.0f}),
                                 tofState(false),
                                 invalidContinuosCount(0),
                                 gxOffset(0.0f),
                                 gyOffset(0.0f),
                                 gzOffset(0.0f),
                                 pitch(0.0f),
                                 roll(0.0f),
                                 lastWake(0)

{
    // TODO: Zero out TransmitterSensorsData struct
}

float SensorService::medianFilter(float *currentReadingValue, uint8_t numberOfReadingValue)
{
    float temp[SENSOR_BUFFER_SIZE];
    for (uint32_t i = 0; i < numberOfReadingValue; i++)
        temp[i] = currentReadingValue[i];
    for (uint32_t i = 1; i < numberOfReadingValue; i++)
    {
        float key = temp[i];
        int8_t j = i - 1;
        while (j >= 0 && temp[j] > key)
        {
            temp[j + 1] = temp[j];
            j--;
        }
        temp[j + 1] = key;
    }
    return temp[numberOfReadingValue / 2];
}

void SensorService::filterDistance(float newData)
{
    distanceHistory[distanceHistoryIndex] = newData;
    distanceHistoryIndex = (distanceHistoryIndex + 1) % SENSOR_BUFFER_SIZE;
    if (distanceHistoryCount < SENSOR_BUFFER_SIZE)
        distanceHistoryCount++;

    float medianValue = medianFilter(distanceHistory, distanceHistoryCount);

    if (!validDistanceRead || fabsf(medianValue - distanceState.selected) >= DISTANCE_SNAP_THRESHOLD)
    {
        for (uint32_t i = 0; i < SENSOR_BUFFER_SIZE; ++i)
            distanceHistory[i] = newData;
        distanceHistoryCount = SENSOR_BUFFER_SIZE;
        distanceState.selected = newData;
        distanceState.smooth = newData;
        return;
    }

    distanceState.smooth = (TOF_EMA_ALPHA * medianValue) + ((1.0 - TOF_EMA_ALPHA) * distanceState.smooth);

    if (fabsf(distanceState.smooth - distanceState.selected) >= DISTANCE_DEADBAND_THRESHOLD)
        distanceState.selected = distanceState.smooth;
}

void SensorService::filterAngle(float newData, FilteredSignal &state)
{
    state.smooth = (ANGLE_EMA_ALPHA * newData) + ((1.0f - ANGLE_EMA_ALPHA) * state.smooth);

    if (fabsf(state.smooth - state.selected) >= ANGLE_DEADBAND_THRESHOLD)
        state.selected = state.smooth;
}

void SensorService::initTOF()
{
    tof.setTimeout(500);
    if (!tof.init())
    {
        Serial.println("TOF400C init failed!");
        tofState = false;
        return;
    }
    tof.setDistanceMode(VL53L1X::Long);
    tof.setMeasurementTimingBudget(100000);
    tof.setROISize(4, 4);
    tof.startContinuous(100);

    tofState = true;
    Serial.println("TOF400C Ready (100ms Precision Mode)!");
}

void SensorService::updateTOF()
{
    if (!tofState || !tof.dataReady())
        return;

    uint32_t rawMm = tof.read(false);
    uint32_t status = tof.ranging_data.range_status;

    bool isSampleValid = !tof.timeoutOccurred() &&
                         rawMm > 0 && rawMm <= 4000 &&
                         (status == 0 || status == 1 || status == 2);

    if (isSampleValid)
    {
        invalidContinuosCount = 0;
        float calibratedDistance = rawMm - TOF_OFFSET;
        if (calibratedDistance < 0.0f)
            calibratedDistance = 0.0f;

        filterDistance(calibratedDistance);
        validDistanceRead = true;
    }
    else
    {
        invalidContinuosCount++;
        if (invalidContinuosCount >= MAX_INVALID_CONTINUOUS)
        {
            validDistanceRead = false;
            distanceHistoryCount = 0;
            distanceState = {-1.0f, -1.0f};
        }
    }
}

bool SensorService::getTOFState()
{
    return tofState;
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
    uint8_t pwr = readMPURegister(0x6B);
    if (pwr == 0xFF || (pwr & 0x40))
    {
        Serial.println("Contact blip detected! Re-waking MPU-6050...");
        initMPU();
        delay(50);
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

void SensorService::init()
{

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(100000);
    Wire.setTimeOut(25);

    initMPU();
    calibrateGyro();
    initTOF();

    resetMPUTime();
}

void SensorService::update()
{
    if (checkAndRecoverMPU())
    {
        updateMPU();
    }

    updateTOF();
}

float SensorService::getDistance(DistanceUnit unit)
{

    if (!validDistanceRead)
        return -1.0f;

    float rawDistance = distanceState.selected;

    if (unit == DistanceUnit::CM)
    {
        return rawDistance / 10.0f;
    }

    if (unit == DistanceUnit::INCH)
    {
        return rawDistance / 25.4f;
    }

    return rawDistance;
}

bool SensorService::isDistanceValid()
{
    return validDistanceRead;
}

float SensorService::getPitch()
{
    return pitchState.selected;
}

float SensorService::getRoll()
{
    return rollState.selected;
}