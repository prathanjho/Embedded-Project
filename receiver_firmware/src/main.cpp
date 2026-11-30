#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include "gpio_config.h"
#include "system_types.h"
#include "input_manager.h"
#include "sensors_service.h"
#include "display_manager.h"
#include "motion_service.h"
#include "telemetry_receiver.h"
#include "cloud_sync.h"

// System Singletons
InputManager inputMgr;
SensorsService sensorsSvc;
DisplayManager displayMgr;
MotionService motionSvc;
TelemetryReceiver telemetryRx;
CloudSync cloudSvc;

// Thread-Shared State & Synchronization
TelemetryPacket sharedTelemetry;
LocalSensorsData sharedLocalSensors;
ReceiverConfig sharedConfig;

SemaphoreHandle_t xDataMutex = nullptr;
QueueHandle_t xButtonQueue = nullptr;

// ---------- Buzzer (task แยก จับเวลาเอง ไม่ขึ้นกับการวาดจอ) ----------
static const int BUZZ_CH = 0; // ใช้เฉพาะ Arduino core 2.x
enum BeepId : uint8_t
{
    BEEP_ENTER,
    BEEP_CANCEL
};
static QueueHandle_t xBeepQueue = nullptr;
static volatile uint8_t gBeepVolume = 5;

static void buzzerOff()
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_BUZZER, 0);
#else
    ledcWrite(BUZZ_CH, 0);
#endif
}

static void buzzerInit()
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_BUZZER, 2000, 10);
#else
    ledcSetup(BUZZ_CH, 2000, 10);
    ledcAttachPin(PIN_BUZZER, BUZZ_CH);
#endif
    buzzerOff();
}

static void beepOn(uint16_t freq)
{
    uint32_t duty = 100 + (uint32_t)gBeepVolume * 41; // volume 1 ~14%, 10 = 50%
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcChangeFrequency(PIN_BUZZER, freq, 10);
    ledcWrite(PIN_BUZZER, duty);
#else
    ledcSetup(BUZZ_CH, freq, 10);
    ledcWrite(BUZZ_CH, duty);
#endif
}

static void beepStart(BeepId id)
{
    if (xBeepQueue)
        xQueueSend(xBeepQueue, &id, 0);
}

void TaskBuzzer(void *pvParameters)
{
    (void)pvParameters;
    BeepId id;
    for (;;)
    {
        if (xQueueReceive(xBeepQueue, &id, portMAX_DELAY) != pdTRUE)
            continue;
        if (gBeepVolume == 0)
            continue;
        if (id == BEEP_ENTER)
        { // ติ๊ก-ติ๊ก สั้น 2 ครั้ง (สูงกว่า)
            beepOn(1200);
            vTaskDelay(pdMS_TO_TICKS(120));
            buzzerOff();
            vTaskDelay(pdMS_TO_TICKS(80));
            beepOn(1200);
            vTaskDelay(pdMS_TO_TICKS(120));
            buzzerOff();
        }
        else
        { // ติ๊ดยาวครั้งเดียว (ต่ำ ตามเดิมที่ดังแล้ว)
            beepOn(600);
            vTaskDelay(pdMS_TO_TICKS(350));
            buzzerOff();
        }
    }
}

// Task 1: Real-time Kinematics (Core 1, Priority 3)
void TaskKinematics(void *pvParameters)
{
    (void)pvParameters;
    uint8_t tick = 0;
    for (;;)
    {
        sensorsSvc.update();
        LocalSensorsData local = sensorsSvc.getLatestReadings();

        TelemetryPacket pkt;
        bool got = telemetryRx.readPacket(pkt);

        motionSvc.update();

        if ((++tick % 5) == 0)
            telemetryRx.sendLocalSensors(local); // ทุก ~50 ms

        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            if (got)
                sharedTelemetry = pkt;
            sharedLocalSensors = local;
            xSemaphoreGive(xDataMutex);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Task 2: UI & Display (Core 0, Priority 2)
void TaskDisplayUI(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        ButtonEvent events[8];
        int n = 0;
        ButtonEvent ev;
        while (n < 7 && xQueueReceive(xButtonQueue, &ev, 0) == pdTRUE)
            events[n++] = ev;
        ev = inputMgr.pollEvent();
        if (ev != BTN_NONE)
            events[n++] = ev;

        TelemetryPacket t;
        LocalSensorsData l;
        ReceiverConfig c;
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(10)) == pdTRUE)
        {
            gBeepVolume = sharedConfig.volume;
            for (int i = 0; i < n; i++)
            {
                if (events[i] == BTN_ENTER_PRESSED)
                    beepStart(BEEP_ENTER);
                else if (events[i] == BTN_CANCEL_PRESSED)
                    beepStart(BEEP_CANCEL);
                displayMgr.handleInput(events[i], sharedConfig);
            }
            t = sharedTelemetry;
            l = sharedLocalSensors;
            c = sharedConfig;
            xSemaphoreGive(xDataMutex);
            displayMgr.render(t, l, c); // วาดนอก mutex
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

// Task 3: Cloud Telemetry & OTA (Core 0, Priority 1)
void TaskCloudAndOTA(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        TelemetryPacket t;
        LocalSensorsData l;
        ReceiverConfig c;
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            t = sharedTelemetry;
            l = sharedLocalSensors;
            c = sharedConfig;
            xSemaphoreGive(xDataMutex);
            cloudSvc.process(t, l, c); // ทำงานนอก mutex กัน UI กระตุก
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void setup()
{
    Serial.begin(115200);

    memset(&sharedTelemetry, 0, sizeof(sharedTelemetry));
    memset(&sharedLocalSensors, 0, sizeof(sharedLocalSensors));
    memset(&sharedConfig, 0, sizeof(sharedConfig));
    sharedConfig.sound_enabled = true;
    sharedConfig.volume = 5;
    sharedConfig.unit_system = UNIT_CM;
    gBeepVolume = sharedConfig.volume;
    buzzerInit();

    xDataMutex = xSemaphoreCreateMutex();
    xButtonQueue = xQueueCreate(8, sizeof(ButtonEvent));
    xBeepQueue = xQueueCreate(4, sizeof(BeepId));

    inputMgr.init(xButtonQueue);
    if (!sensorsSvc.init())
        Serial.println("Sensors init FAILED");
    if (!displayMgr.init())
        Serial.println("Display init FAILED");
    motionSvc.init();
    telemetryRx.init();
    cloudSvc.init(sharedConfig);

    xTaskCreatePinnedToCore(TaskBuzzer, "Buzz", 2048, nullptr, 1, nullptr, 0);
    xTaskCreatePinnedToCore(TaskKinematics, "Kin", 4096, nullptr, 3, nullptr, 1);
    xTaskCreatePinnedToCore(TaskDisplayUI, "UI", 4096, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(TaskCloudAndOTA, "Cloud", 8192, nullptr, 1, nullptr, 0);

    beepStart(BEEP_ENTER); // เสียงทดสอบตอนบูต (ลบบรรทัดนี้ได้เมื่อไม่ต้องการ)
}

void loop()
{
    vTaskDelete(NULL);
}