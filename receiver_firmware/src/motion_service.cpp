#include "motion_service.h"

#include <math.h>
#include <freertos/FreeRTOS.h>

// ---------------------------------------------------------------------------
// Receiver MotionService: pan/tilt servos (LEDC, 50 Hz) + passive buzzer (LEDC tone).
//
// Threading rules:
//   * setTarget / resetToHome / holdCurrentPosition / update must be called from the SAME
//     task (the Kinematics task, Core 1).
//   * beep() and playLockTone() may be called from any task (e.g. the UI task). They only
//     post a request; update() performs the actual LEDC writes, so the hardware is only
//     ever touched from one task and nothing here blocks.
// ---------------------------------------------------------------------------

namespace {

// ---- Mechanical safety limits (degrees). Tighten these to your real gimbal stops. ----
constexpr float PAN_MIN_DEG  = 10.0f;
constexpr float PAN_MAX_DEG  = 170.0f;
constexpr float TILT_MIN_DEG = 30.0f;
constexpr float TILT_MAX_DEG = 150.0f;
constexpr float HOME_DEG     = 90.0f;

// ---- Motion profile ----
constexpr float MAX_SPEED_DPS       = 120.0f;  // slew limit, independent of loop timing
constexpr float TARGET_DEADBAND_DEG = 0.3f;    // ignore target changes smaller than this (kills jitter)
constexpr float MAX_DT_S            = 0.05f;

// ---- Servo PWM ----
constexpr uint32_t SERVO_FREQ_HZ   = 50;
constexpr uint8_t  SERVO_RES_BITS  = 16;
constexpr uint32_t SERVO_PERIOD_US = 20000;
constexpr float    SERVO_MIN_US    = 500.0f;   // pulse at 0 deg.   SG90-class: ~500; adjust per servo
constexpr float    SERVO_MAX_US    = 2500.0f;  // pulse at 180 deg. SG90-class: ~2400-2500

// ---- LEDC channels (core 2.x API). Channels 0/1 share a 50 Hz timer, channel 2 has its own. ----
constexpr uint8_t CH_PAN    = 0;
constexpr uint8_t CH_TILT   = 1;
constexpr uint8_t CH_BUZZER = 2;
constexpr uint8_t BUZZER_RES_BITS = 10;
constexpr uint32_t BUZZER_BASE_HZ = 2000;

// ---- Audio ----
struct ToneStep { uint16_t freq; uint16_t ms; };   // freq 0 = silence
constexpr uint16_t BEEP_MIN_HZ = 100;
constexpr uint16_t BEEP_MAX_HZ = 10000;
constexpr uint16_t BEEP_MAX_MS = 5000;

enum ReqKind : uint8_t { REQ_NONE = 0, REQ_BEEP, REQ_LOCK };

struct State {
    bool     inited = false;
    uint32_t last_us = 0;
    uint32_t last_pan_duty  = 0xFFFFFFFFu;
    uint32_t last_tilt_duty = 0xFFFFFFFFu;

    // audio player (touched only by update())
    ToneStep seq[4] = {};
    uint8_t  seq_len = 0, seq_idx = 0;
    bool     playing = false;
    uint32_t step_end_ms = 0;

    // shared with other tasks, protected by `mux`
    uint8_t  req_kind = REQ_NONE;
    uint16_t req_freq = 0, req_ms = 0;
    bool     lock_tone_played = false;   // one lock tone per lock
};

State        S;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ---- LEDC wrappers: core 2.x (channel based) vs core 3.x (pin based) ----
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  inline void pwmAttach(int pin, uint8_t, uint32_t freq, uint8_t bits) { ledcAttach(pin, freq, bits); }
  inline void pwmWrite(int pin, uint8_t, uint32_t duty)               { ledcWrite(pin, duty); }
  inline void pwmTone(int pin, uint8_t, uint32_t freq)                { ledcWriteTone(pin, freq); }
#else
  inline void pwmAttach(int pin, uint8_t ch, uint32_t freq, uint8_t bits) { ledcSetup(ch, freq, bits); ledcAttachPin(pin, ch); }
  inline void pwmWrite(int, uint8_t ch, uint32_t duty)                    { ledcWrite(ch, duty); }
  inline void pwmTone(int, uint8_t ch, uint32_t freq)                     { ledcWriteTone(ch, freq); }
#endif

inline float clampf(float v, float lo, float hi) { return fminf(fmaxf(v, lo), hi); }

// Move `cur` toward `tgt` by at most `maxStep`.
inline float slew(float cur, float tgt, float maxStep) {
    const float d = tgt - cur;
    if (fabsf(d) <= maxStep) return tgt;
    return cur + (d > 0 ? maxStep : -maxStep);
}

void stopTone() {
    pwmTone(PIN_BUZZER, CH_BUZZER, 0);
    pwmWrite(PIN_BUZZER, CH_BUZZER, 0);   // idle low
}

void beginStep(uint8_t idx, uint32_t nowMs) {
    const ToneStep& st = S.seq[idx];
    if (st.freq == 0) stopTone();
    else              pwmTone(PIN_BUZZER, CH_BUZZER, st.freq);
    S.step_end_ms = nowMs + st.ms;
}

void startSequence(uint32_t nowMs) {
    S.seq_idx = 0;
    S.playing = true;
    beginStep(0, nowMs);
}

}  // namespace

// =====================================================================

MotionService::MotionService() {
    current_pan = current_tilt = HOME_DEG;
    target_pan  = target_tilt  = HOME_DEG;
    is_locked   = false;
}

uint32_t MotionService::degToDuty(float deg) {
    deg = clampf(deg, 0.0f, 180.0f);
    const float pulse_us = SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
    const uint32_t max_duty = (1u << SERVO_RES_BITS) - 1u;
    return (uint32_t)(pulse_us * (float)max_duty / (float)SERVO_PERIOD_US + 0.5f);
}

void MotionService::init() {
    pwmAttach(PIN_SERVO_PAN,  CH_PAN,    SERVO_FREQ_HZ, SERVO_RES_BITS);
    pwmAttach(PIN_SERVO_TILT, CH_TILT,   SERVO_FREQ_HZ, SERVO_RES_BITS);
    pwmAttach(PIN_BUZZER,     CH_BUZZER, BUZZER_BASE_HZ, BUZZER_RES_BITS);
    stopTone();

    // Start at home. Note: servos jump to 90 deg when this runs.
    current_pan = current_tilt = HOME_DEG;
    target_pan  = target_tilt  = HOME_DEG;
    is_locked = false;
    S.last_pan_duty  = degToDuty(current_pan);
    S.last_tilt_duty = degToDuty(current_tilt);
    pwmWrite(PIN_SERVO_PAN,  CH_PAN,  S.last_pan_duty);
    pwmWrite(PIN_SERVO_TILT, CH_TILT, S.last_tilt_duty);

    S.last_us = 0;
    S.inited = true;
}

void MotionService::setTarget(float pan_deg, float tilt_deg) {
    if (isnan(pan_deg) || isnan(tilt_deg)) return;

    const float pan  = clampf(pan_deg,  PAN_MIN_DEG,  PAN_MAX_DEG);
    const float tilt = clampf(tilt_deg, TILT_MIN_DEG, TILT_MAX_DEG);

    // A new tracking target means we are no longer locked.
    is_locked = false;
    portENTER_CRITICAL(&mux);
    S.lock_tone_played = false;
    portEXIT_CRITICAL(&mux);

    if (fabsf(pan  - target_pan)  >= TARGET_DEADBAND_DEG) target_pan  = pan;
    if (fabsf(tilt - target_tilt) >= TARGET_DEADBAND_DEG) target_tilt = tilt;
}

void MotionService::resetToHome() {
    target_pan  = HOME_DEG;
    target_tilt = HOME_DEG;
    is_locked = false;
    portENTER_CRITICAL(&mux);
    S.lock_tone_played = false;
    portEXIT_CRITICAL(&mux);
}

void MotionService::holdCurrentPosition() {
    if (is_locked) return;            // idempotent: safe to call every loop while locked
    target_pan  = current_pan;
    target_tilt = current_tilt;
    is_locked = true;
}

void MotionService::update() {
    if (!S.inited) return;

    const uint32_t now_us = micros();
    const uint32_t now_ms = millis();

    // ---------------- audio ----------------
    uint8_t kind; uint16_t rf, rm;
    portENTER_CRITICAL(&mux);
    kind = S.req_kind; rf = S.req_freq; rm = S.req_ms;
    S.req_kind = REQ_NONE;
    portEXIT_CRITICAL(&mux);

    if (kind == REQ_BEEP) {
        S.seq[0] = { rf, rm };
        S.seq_len = 1;
        startSequence(now_ms);
    } else if (kind == REQ_LOCK) {
        S.seq[0] = { 1200, 80 };
        S.seq[1] = { 0,    40 };
        S.seq[2] = { 1800, 140 };
        S.seq_len = 3;
        startSequence(now_ms);
    }

    if (S.playing && (int32_t)(now_ms - S.step_end_ms) >= 0) {
        S.seq_idx++;
        if (S.seq_idx >= S.seq_len) {
            stopTone();
            S.playing = false;
        } else {
            beginStep(S.seq_idx, now_ms);
        }
    }

    // ---------------- servos ----------------
    float dt = (S.last_us == 0) ? 0.0f : (now_us - S.last_us) * 1e-6f;   // unsigned math handles wrap
    S.last_us = (now_us == 0) ? 1 : now_us;
    if (dt > MAX_DT_S) dt = MAX_DT_S;

    const float maxStep = MAX_SPEED_DPS * dt;
    current_pan  = slew(current_pan,  target_pan,  maxStep);
    current_tilt = slew(current_tilt, target_tilt, maxStep);

    // Only touch the hardware when the duty actually changes (less jitter, less bus traffic)
    const uint32_t dp = degToDuty(current_pan);
    const uint32_t dt_duty = degToDuty(current_tilt);
    if (dp != S.last_pan_duty)        { pwmWrite(PIN_SERVO_PAN,  CH_PAN,  dp);      S.last_pan_duty  = dp; }
    if (dt_duty != S.last_tilt_duty)  { pwmWrite(PIN_SERVO_TILT, CH_TILT, dt_duty); S.last_tilt_duty = dt_duty; }
}

void MotionService::beep(uint16_t freq_hz, uint16_t duration_ms) {
    if (duration_ms == 0) return;
    if (freq_hz != 0) freq_hz = (uint16_t)fminf(fmaxf((float)freq_hz, BEEP_MIN_HZ), BEEP_MAX_HZ);
    if (duration_ms > BEEP_MAX_MS) duration_ms = BEEP_MAX_MS;

    portENTER_CRITICAL(&mux);
    S.req_kind = REQ_BEEP;
    S.req_freq = freq_hz;
    S.req_ms   = duration_ms;
    portEXIT_CRITICAL(&mux);
}

void MotionService::playLockTone() {
    portENTER_CRITICAL(&mux);
    if (!S.lock_tone_played) {          // once per lock, even if called every loop
        S.lock_tone_played = true;
        S.req_kind = REQ_LOCK;
    }
    portEXIT_CRITICAL(&mux);
}