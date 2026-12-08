#include "display_manager.h"
#include <math.h>

// 1 = ใช้ข้อมูลจำลอง (แบต 78%) ตั้งเป็น 0 เมื่อต่อเซ็นเซอร์จริง
#define UI_DEMO_MODE 0

static const uint32_t MEASURE_MS = 3000; // เวลาโหลดของโหมด Lock
static const float BATT_EMPTY_V = 6.4f;  // 2S LiPo empty
static const float BATT_FULL_V = 8.4f;   // 2S LiPo full

// ---------- คำนวณระยะจริงจาก ControlPacket ของ Transmitter ----------
struct Measurement
{
    bool valid;
    float direct_cm, vert_cm, horiz_cm, angle_deg;
};

static Measurement fromRemotePacket(const ControlPacket &remote, const LocalSensorsData &local)
{
    Measurement m{false, 0.0f, 0.0f, 0.0f, 0.0f};
    if (!remote.cvDetected || remote.distance <= 20.0f)
        return m;

    // ControlPacket.distance ส่งมาเป็น mm -> แปลงเป็น cm
    m.valid = true;
    m.direct_cm = remote.distance / 10.0f;

    // ใช้มุม pitch จาก Transmitter ถ้ามีค่า ไม่งั้นใช้ค่าจาก MPU6050 ของ Receiver
    m.angle_deg = (fabsf(remote.pitchDeg) > 0.05f) ? remote.pitchDeg : local.pitch_deg;

    float rad = m.angle_deg * (PI / 180.0f);
    m.horiz_cm = m.direct_cm * cosf(rad);
    m.vert_cm = m.direct_cm * sinf(rad);
    return m;
}

// ---------- หน่วย ----------
static void printLen(Adafruit_GFX &d, float cm, UnitSystem u)
{
    switch (u)
    {
    case UNIT_MM:
        d.print(cm * 10.0f, 0);
        d.print(" mm");
        break;
    case UNIT_M:
        d.print(cm / 100.0f, 2);
        d.print(" m");
        break;
    case UNIT_INCH:
        d.print(cm / 2.54f, 1);
        d.print(" in");
        break;
    case UNIT_FT:
        d.print(cm / 30.48f, 2);
        d.print(" ft");
        break;
    default:
        d.print(cm, 1);
        d.print(" cm");
        break;
    }
}

static const char *unitName(UnitSystem u)
{
    switch (u)
    {
    case UNIT_MM:
        return "mm";
    case UNIT_M:
        return "m";
    case UNIT_INCH:
        return "inch";
    case UNIT_FT:
        return "ft";
    default:
        return "cm";
    }
}

// ---------- แบตเตอรี่ ----------
static int batteryPercent(float v)
{
#if UI_DEMO_MODE
    (void)v;
    return 78;
#else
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
#endif
}

static void drawBattery(Adafruit_GFX &d, int pct)
{
    d.drawRect(88, 1, 11, 8, SH110X_WHITE);              // ตัวแบต
    d.fillRect(99, 3, 2, 4, SH110X_WHITE);               // ขั้วบวก
    d.fillRect(90, 3, (pct * 7) / 100, 4, SH110X_WHITE); // ระดับแบต
    d.setTextColor(SH110X_WHITE);
    d.setCursor(102, 1);
    d.print(pct);
    d.print("%");
}

// ---------- แถบแท็บ (เหลือ 2 แท็บ: LOCK และ SET) ----------
static void drawTabBar(Adafruit_GFX &d, ScreenMode mode, int pct)
{
    const char *names[2] = {"LOCK", "SET"};
    const int xs[2] = {0, 42};
    const int ws[2] = {40, 40};
    const int tx[2] = {8, 11};

    for (int i = 0; i < 2; i++)
    {
        if (i == (int)mode)
        {
            d.fillRect(xs[i], 0, ws[i], 11, SH110X_WHITE);
            d.setTextColor(SH110X_BLACK);
        }
        else
        {
            d.drawRect(xs[i], 0, ws[i], 11, SH110X_WHITE);
            d.setTextColor(SH110X_WHITE);
        }
        d.setCursor(xs[i] + tx[i], 2);
        d.print(names[i]);
    }
    d.setTextColor(SH110X_WHITE);
    drawBattery(d, pct);
}

// ---------- หน้าโหลด / ผลลัพธ์ ----------
static void drawSpinner(Adafruit_GFX &d, int cx, int cy, int r)
{
    float a = (millis() / 80) * 0.7854f;
    d.drawCircle(cx, cy, r, SH110X_WHITE);
    d.drawLine(cx, cy, cx + (int)(r * cosf(a)), cy + (int)(r * sinf(a)), SH110X_WHITE);
}

static void drawLoading(Adafruit_GFX &d, uint32_t elapsed, const char *statusText)
{
    drawSpinner(d, 64, 24, 8);
    d.setCursor(28, 36);
    d.print(statusText);
    d.drawRect(14, 46, 100, 6, SH110X_WHITE);
    int w = (int)((elapsed * 96UL) / MEASURE_MS);
    if (w > 96)
        w = 96;
    d.fillRect(16, 48, w, 2, SH110X_WHITE);
    d.setCursor(1, 56);
    d.print("Press CANCEL to abort");
}

static void drawResults(Adafruit_GFX &d, const Measurement &m, UnitSystem u, const char *hint)
{
    if (!m.valid)
    {
        drawSpinner(d, 64, 26, 8);
        d.setCursor(18, 40);
        d.print("Searching Target...");
        d.setCursor(0, 55);
        d.print(hint);
        return;
    }

    d.setCursor(0, 13);
    d.print("Direct:");
    d.setCursor(48, 13);
    printLen(d, m.direct_cm, u);
    d.setCursor(0, 23);
    d.print("Vert:");
    d.setCursor(48, 23);
    printLen(d, m.vert_cm, u);
    d.setCursor(0, 33);
    d.print("Horiz:");
    d.setCursor(48, 33);
    printLen(d, m.horiz_cm, u);
    d.setCursor(0, 43);
    d.print("Angle:");
    d.setCursor(48, 43);
    d.print(m.angle_deg, 1);
    d.print(" deg");
    d.setCursor(0, 55);
    d.print(hint);
}

// ---------- Settings helpers ----------
static SettingItem nextSetting(SettingItem s, int dir)
{
    do
    {
        s = (SettingItem)(((int)s + dir + SETTING_COUNT) % SETTING_COUNT);
    } while (s == SETTING_BATTERY);
    return s;
}

static void adjustSetting(SettingItem s, ReceiverConfig &c, int delta)
{
    if (s == SETTING_SOUND)
    {
        int v = (int)c.volume + delta;
        if (v < 0)
            v = 0;
        if (v > 10)
            v = 10;
        c.volume = (uint8_t)v;
        c.sound_enabled = (v > 0);
    }
    else if (s == SETTING_METRIC_UNIT)
    {
        c.unit_system = (UnitSystem)(((int)c.unit_system + delta + UNIT_COUNT) % UNIT_COUNT);
    }
}

// ---------- class ----------
DisplayManager::DisplayManager()
    : display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1),
      current_mode(MODE_LOCK_POSITION),
      current_view(VIEW_DESC),
      current_setting(SETTING_SOUND),
      editing(false),
      data_locked(false),
      data_sent(false),
      send_requested(false),
      measure_start_ms(0) {}

bool DisplayManager::init()
{
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    if (!display.begin(0x3C, true))
        return false; // ถ้าไม่ติดลอง 0x3D
    display.clearDisplay();
    display.display();
    delay(50);
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);
    return true;
}

void DisplayManager::handleInput(ButtonEvent event, ReceiverConfig &config)
{
    bool inSettings = (current_mode == MODE_SETTINGS);

    switch (event)
    {
    case BTN_LEFT_PRESSED:
    case BTN_RIGHT_PRESSED:
    {
        int dir = (event == BTN_RIGHT_PRESSED) ? 1 : -1;
        if (inSettings && editing)
        {
            adjustSetting(current_setting, config, dir);
        }
        else if (current_view == VIEW_DESC)
        {
            current_mode = (ScreenMode)(((int)current_mode + dir + MODE_COUNT) % MODE_COUNT);
            editing = false;
        }
        break;
    }

    case BTN_UP_PRESSED:
    case BTN_DOWN_PRESSED:
    {
        if (!inSettings)
            break;
        int dir = (event == BTN_DOWN_PRESSED) ? 1 : -1;
        if (editing)
            adjustSetting(current_setting, config, -dir);
        else
            current_setting = nextSetting(current_setting, dir);
        break;
    }

    case BTN_ENTER_PRESSED:
        if (inSettings)
        {
            if (current_setting == SETTING_SOUND || current_setting == SETTING_METRIC_UNIT)
                editing = !editing;
        }
        else if (current_view == VIEW_DESC)
        {
            current_view = VIEW_LIVE_DATA;
            data_locked = false;
            data_sent = false;
            send_requested = false;
            measure_start_ms = millis();
        }
        else if (current_view == VIEW_LIVE_DATA && data_locked)
        {
            // กด ENTER ซ้ำหลังล็อกค่าเสร็จแล้ว -> สั่งส่งข้อมูลไป Blynk
            send_requested = true;
            data_sent = true;
        }
        break;

    case BTN_CANCEL_PRESSED:
        if (inSettings)
        {
            if (editing)
                editing = false;
            else
                current_mode = MODE_LOCK_POSITION;
        }
        else
        {
            current_view = VIEW_DESC;
            data_locked = false;
            data_sent = false;
            send_requested = false;
        }
        break;

    default:
        break;
    }
}

void DisplayManager::render(const ControlPacket &remote,
                            const LocalSensorsData &local,
                            const ReceiverConfig &config)
{
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);

    int pct = (local.battery_percent > 0) ? local.battery_percent : batteryPercent(local.battery_voltage);
    drawTabBar(display, current_mode, pct);

    switch (current_mode)
    {
    case MODE_LOCK_POSITION:
        drawLockScreen(remote, local, config);
        break;
    case MODE_SETTINGS:
        drawSettingsScreen(local, config);
        break;
    default:
        break;
    }
    display.display();
}

void DisplayManager::drawLockScreen(const ControlPacket &remote, const LocalSensorsData &local, const ReceiverConfig &config)
{
    if (current_view == VIEW_DESC)
    {
        data_locked = false;
        display.setCursor(0, 16);
        display.print("Lock Position");
        display.setCursor(0, 28);
        display.print("Measure once, then");
        display.setCursor(0, 38);
        display.print("hold the position");
        display.setCursor(0, 55);
        display.print("[ENTER] Start");
        return;
    }

    Measurement m = fromRemotePacket(remote, local);

    if (!local.laser_hit || !m.valid)
    {
        data_locked = false;
        uint32_t elapsed = (millis() - measure_start_ms) % MEASURE_MS;
        drawLoading(display, elapsed, m.valid ? "Aligning Laser..." : "Searching...");
        return;
    }

    data_locked = true;
    const char *footer = data_sent ? "SENT!   [CANCEL] Back" : "[ENTER]Send [ESC]Back";
    drawResults(display, m, config.unit_system, footer);
}

void DisplayManager::drawSettingsScreen(const LocalSensorsData &local, const ReceiverConfig &config)
{
    (void)local;
    const SettingItem items[2] = {SETTING_SOUND, SETTING_METRIC_UNIT};

    for (int i = 0; i < 2; i++)
    {
        int y = 18 + i * 14;
        bool sel = (items[i] == current_setting);
        bool ed = sel && editing;
        uint16_t fg = ed ? SH110X_BLACK : SH110X_WHITE;

        if (ed)
            display.fillRect(0, y - 2, 128, 11, SH110X_WHITE);
        display.setTextColor(fg);
        display.setCursor(0, y);
        display.print(sel ? "> " : "  ");

        switch (items[i])
        {
        case SETTING_SOUND:
            display.print("Sound");
            for (int s = 0; s < 10; s++)
            {
                int x = 54 + s * 6;
                if (s < config.volume)
                    display.fillRect(x, y, 5, 7, fg);
                else
                    display.drawRect(x, y, 5, 7, fg);
            }
            break;
        case SETTING_METRIC_UNIT:
            display.print("Unit: ");
            display.print(unitName(config.unit_system));
            break;
        default:
            break;
        }
    }
    display.setTextColor(SH110X_WHITE);
    display.setCursor(0, 55);
    display.print(editing ? "UP/DN:change OK:done" : "OK:edit  CANCEL:back");
}