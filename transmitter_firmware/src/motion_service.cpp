#include "motion_service.h"

MotionService::MotionService()
    : defaultDegree{90.0f, 30.0f},
      currentDegree(defaultDegree),
      targetDegree(defaultDegree),
      lastTick(0),
      isLocked(false),
      laserState(false)
{
}

uint32_t MotionService::microSecondToDuty(float microSecond)
{

    uint32_t maxValue = (1 << PWM_RESOLUTION) - 1;

    return (uint32_t)round(microSecond / 20000.0 * maxValue);
}

float MotionService::degreeTomicroSecond(float degree)
{

    return MIN_US + (degree / 180.0) * (MAX_US - MIN_US);
}

void MotionService::init()
{

    ledcAttach(PIN_SERVO_PAN, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttach(PIN_SERVO_TILT, PWM_FREQUENCY, PWM_RESOLUTION);

    ledcWrite(PIN_SERVO_PAN, microSecondToDuty(degreeTomicroSecond(currentDegree.Pan)));
    ledcWrite(PIN_SERVO_TILT, microSecondToDuty(degreeTomicroSecond(currentDegree.Tilt)));

    pinMode(PIN_LASER_DIODE, OUTPUT);
    digitalWrite(PIN_LASER_DIODE, LOW);
}

void MotionService::setLaserState(bool state)
{
    laserState = state;
    digitalWrite(PIN_LASER_DIODE, state ? HIGH : LOW);
}

void MotionService::resetToHome()
{
    // TODO: Set target angles to home pose (90, 30) and clear lock
    if (getIsLocked())
        alterLock();
    setTargetDegree(defaultDegree);
}

void MotionService::holdCurrentPosition()
{
    // TODO: Freeze current position and set is_locked to true

    setTargetDegree(getCurrentDegree());
    if (!getIsLocked())
        alterLock();
}

float MotionService::stepAxis(float current, float target) const
{
    float error = target - current;
    if (fabs(error) <= MIN_STEP_DEG)
    {
        return target;
    }

    float step = error * LERP_FACTOR;
    if (fabs(step) < MIN_STEP_DEG)
    {
        step = (error > 0.0f) ? MIN_STEP_DEG : -MIN_STEP_DEG;
    }
    return current + step;
}

void MotionService::update()
{
    // TODO: Smooth interpolation (lerp) from current to target angle, write PWM

    unsigned long now = millis();
    if (now - lastTick < TICK_MS)
        return;
    lastTick = now;

    currentDegree.Pan = stepAxis(currentDegree.Pan, targetDegree.Pan);
    currentDegree.Tilt = stepAxis(currentDegree.Tilt, targetDegree.Tilt);

    ledcWrite(PIN_SERVO_PAN, microSecondToDuty(degreeTomicroSecond(currentDegree.Pan)));
    ledcWrite(PIN_SERVO_TILT, microSecondToDuty(degreeTomicroSecond(currentDegree.Tilt)));
}

MotionService::DegreePosition MotionService::getCurrentDegree()
{
    return currentDegree;
}
MotionService::DegreePosition MotionService::getTargetDegree()
{
    return targetDegree;
}

void MotionService::setTargetDegree(float panDeg, float tiltDeg)
{
    if (isLocked)
        return;
    panDeg = (float)max(0.0f, min(180.0f, panDeg));
    tiltDeg = (float)max(20.0f, min(90.0f, tiltDeg));
    targetDegree = {panDeg, tiltDeg};
}

void MotionService::setTargetDegree(DegreePosition target)
{
    setTargetDegree(target.Pan, target.Tilt);
}

void MotionService::alterLock()
{
    isLocked = !isLocked;
}

bool MotionService::getIsLocked()
{
    return isLocked;
}

bool MotionService::getLaserState()
{
    return laserState;
}