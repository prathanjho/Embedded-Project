#define BLYNK_PRINT Serial
#include "secrets.h"
#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>

char ssid[] = WIFI_SSID;
char pass[] = WIFI_PASS;

BlynkTimer timer;

float readDistance() { return 10.0; }
float readAngleDeg() { return 30.0; }

void sendData() {
  float slope = readDistance();       // ระยะจริง
  float angle = readAngleDeg();       // องศา
  float rad   = angle * PI / 180.0;

  float vertical   = slope * sin(rad);   // ระยะดิ่ง
  float horizontal = slope * cos(rad);   // ระยะระนาบ

  Blynk.virtualWrite(V0, slope);
  Blynk.virtualWrite(V1, vertical);
  Blynk.virtualWrite(V2, horizontal);
  Blynk.virtualWrite(V3, angle);
}

void setup() {
  Serial.begin(74880);
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
  //timer.setInterval(5000L, sendData);
}

void loop() {
  Blynk.run();
  timer.run();
}
