#include "sensors_service.h"

SensorsService::SensorsService() : last_imu_time(0) {
    // TODO: Zero out TransmitterSensorsData struct
}

bool SensorsService::init() {
    // TODO: Init Wire, configure MPU6050, initialize and start continuous TOF400C readings
    return true;
}

void SensorsService::update() {
    updateMPU6050();
    updateTOF();
}

void SensorsService::updateMPU6050() {
    // TODO: Read raw accel/gyro registers, compute pitch/roll, apply filter
}

void SensorsService::updateTOF() {
    // TODO: Read distance from tofSensor, verify timeout/validity
}

TransmitterSensorsData SensorsService::getLatestReadings() {
    return data;
}