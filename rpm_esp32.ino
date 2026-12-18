/*
  Remote Patient Monitoring - ESP32 firmware
  Sends 8 readings to ThingSpeak (data logging) and Blynk (live dashboard):
    ThingSpeak field / Blynk pin
      field1 / V0  Heart rate (bpm)        field5 / V4  Diastolic BP (mmHg)
      field2 / V1  SpO2 (%)                field6 / V5  Respiration rate (/min)
      field3 / V2  Body temperature (C)    field7 / V6  Room temperature (C)
      field4 / V3  Systolic BP (mmHg)      field8 / V7  Room humidity (%)
  Hardware:
    - ESP32 DevKit
    - MAX30102 pulse oximeter  (SDA -> GPIO21, SCL -> GPIO22, VIN -> 3.3V, GND)
    - DS18B20 temperature probe (DATA -> GPIO4 with 4.7k pull-up to 3.3V)
    - DHT11 room sensor        (DATA -> GPIO15)
    - Optional UART BP module  (module TX -> GPIO16, RX -> GPIO17), e.g. KM-55 style
      modules that print "sys,dia,pulse" lines. Without it, BP sends 0.
    Respiration rate is estimated from the slow baseline swing of the PPG (IR) signal;
    treat it as approximate.
  Libraries (Arduino Library Manager):
    - Blynk  (by Volodymyr Shymanskyy)
    - ThingSpeak (by MathWorks)
    - SparkFun MAX3010x Pulse and Proximity Sensor Library
    - OneWire, DallasTemperature
    - DHT sensor library (Adafruit)
  Educational prototype only - not a medical device.
*/

// ---- Blynk template info (copy from Blynk Console > Template > Firmware configuration) ----
#define BLYNK_TEMPLATE_ID   "TMPLxxxxxxxx"
#define BLYNK_TEMPLATE_NAME "Patient Monitor"
#define BLYNK_AUTH_TOKEN    "YOUR_BLYNK_DEVICE_TOKEN"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <ThingSpeak.h>
#include <Wire.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"
#include <OneWire.h>
#include <DallasTemperature.h>
#include <DHT.h>

// ---- Wi-Fi ----
char ssid[] = "YOUR_WIFI_NAME";
char pass[] = "YOUR_WIFI_PASSWORD";

// ---- ThingSpeak ----
unsigned long tsChannel = 0000000;            // your channel ID
const char*   tsWriteKey = "YOUR_WRITE_API_KEY";
const unsigned long TS_INTERVAL = 20000;      // free plan: min 15 s between writes

// ---- Alert thresholds (match the dashboard) ----
const int   HR_LOW = 50, HR_HIGH = 120;
const int   SPO2_LOW = 92;
const float TEMP_HIGH = 38.0;
const int   SYS_LOW = 90, SYS_HIGH = 140;
const int   RR_LOW = 12, RR_HIGH = 20;

// ---- Sensors ----
MAX30105 pox;
OneWire oneWire(4);
DallasTemperature tempSensor(&oneWire);
DHT dht(15, DHT11);
HardwareSerial BP(2);                         // UART2 on GPIO16/17

#define BUF_LEN 100
uint32_t irBuf[BUF_LEN], redBuf[BUF_LEN];
int32_t spo2, heartRate;
int8_t  spo2Valid, hrValid;

WiFiClient tsClient;
BlynkTimer timer;
unsigned long lastTs = 0;
float lastHR = 0, lastSpO2 = 0, lastTemp = 0;
float lastSys = 0, lastDia = 0, lastRR = 0, roomT = 0, roomH = 0;

void readOximeter() {
  // Collect 100 samples (~4 s at 25 sps), keeping Blynk alive while waiting
  for (int i = 0; i < BUF_LEN; i++) {
    while (!pox.available()) { pox.check(); Blynk.run(); }
    redBuf[i] = pox.getRed();
    irBuf[i]  = pox.getIR();
    pox.nextSample();
  }
  maxim_heart_rate_and_oxygen_saturation(irBuf, BUF_LEN, redBuf,
                                         &spo2, &spo2Valid, &heartRate, &hrValid);
  bool fingerOn = irBuf[BUF_LEN - 1] > 50000;
  if (fingerOn && hrValid && heartRate > 30 && heartRate < 220) lastHR = heartRate;
  if (fingerOn && spo2Valid && spo2 > 70 && spo2 <= 100)        lastSpO2 = spo2;
  if (!fingerOn) { lastHR = 0; lastSpO2 = 0; lastRR = 0; return; }

  // Approximate respiration: count slow peaks of the smoothed IR baseline over the 4 s window
  // (respiration modulates the PPG baseline). Average over several windows for stability.
  static float rrAvg = 0;
  float prev = 0, smooth = irBuf[0];
  int peaks = 0; bool rising = false;
  for (int i = 1; i < BUF_LEN; i++) {
    smooth = 0.9 * smooth + 0.1 * irBuf[i];
    if (smooth > prev) rising = true;
    else if (rising && smooth < prev) { peaks++; rising = false; }
    prev = smooth;
  }
  float rrNow = peaks * 15.0;                  // peaks per 4 s -> per minute
  if (rrNow >= 6 && rrNow <= 40) rrAvg = rrAvg == 0 ? rrNow : 0.8 * rrAvg + 0.2 * rrNow;
  lastRR = round(rrAvg);
}

void readRoom() {
  float t = dht.readTemperature(), h = dht.readHumidity();
  if (!isnan(t)) roomT = t;
  if (!isnan(h)) roomH = h;
}

void readBP() {
  // Expects lines like "121,79,72" from the BP module after each measurement
  while (BP.available()) {
    String line = BP.readStringUntil('\n');
    int a = line.indexOf(','), b = line.indexOf(',', a + 1);
    if (a > 0) {
      int s = line.substring(0, a).toInt();
      int d = line.substring(a + 1, b > 0 ? b : line.length()).toInt();
      if (s > 60 && s < 250 && d > 30 && d < 150) { lastSys = s; lastDia = d; }
    }
  }
}

void readTemperature() {
  tempSensor.requestTemperatures();
  float t = tempSensor.getTempCByIndex(0);
  if (t > 20 && t < 45) lastTemp = t;
}

void sendToBlynk() {
  Blynk.virtualWrite(V0, lastHR);
  Blynk.virtualWrite(V1, lastSpO2);
  Blynk.virtualWrite(V2, lastTemp);
  Blynk.virtualWrite(V3, lastSys);
  Blynk.virtualWrite(V4, lastDia);
  Blynk.virtualWrite(V5, lastRR);
  Blynk.virtualWrite(V6, roomT);
  Blynk.virtualWrite(V7, roomH);

  // Create these events in Blynk Console > Template > Events (enable notifications)
  if (lastHR > 0 && (lastHR < HR_LOW || lastHR > HR_HIGH))
    Blynk.logEvent("abnormal_hr", String("Heart rate: ") + lastHR + " bpm");
  if (lastSpO2 > 0 && lastSpO2 < SPO2_LOW)
    Blynk.logEvent("low_spo2", String("SpO2: ") + lastSpO2 + " %");
  if (lastTemp > TEMP_HIGH)
    Blynk.logEvent("fever", String("Temperature: ") + lastTemp + " C");
  if (lastSys > 0 && (lastSys < SYS_LOW || lastSys > SYS_HIGH))
    Blynk.logEvent("abnormal_bp", String("BP: ") + lastSys + "/" + lastDia + " mmHg");
  if (lastRR > 0 && (lastRR < RR_LOW || lastRR > RR_HIGH))
    Blynk.logEvent("abnormal_rr", String("Respiration: ") + lastRR + " /min");
}

void sendToThingSpeak() {
  ThingSpeak.setField(1, lastHR);
  ThingSpeak.setField(2, lastSpO2);
  ThingSpeak.setField(3, lastTemp);
  ThingSpeak.setField(4, lastSys);
  ThingSpeak.setField(5, lastDia);
  ThingSpeak.setField(6, lastRR);
  ThingSpeak.setField(7, roomT);
  ThingSpeak.setField(8, roomH);
  int code = ThingSpeak.writeFields(tsChannel, tsWriteKey);
  Serial.println(code == 200 ? "ThingSpeak: OK" : "ThingSpeak error: " + String(code));
}

void setup() {
  Serial.begin(115200);
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);   // add "blr1.blynk.cloud", 80 if your account is on the India server
  ThingSpeak.begin(tsClient);

  if (!pox.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found - check wiring");
    while (1) delay(1000);
  }
  // ledBrightness, sampleAverage, ledMode(2=Red+IR), sampleRate, pulseWidth, adcRange
  pox.setup(60, 4, 2, 100, 411, 4096);
  tempSensor.begin();
  dht.begin();
  BP.begin(9600, SERIAL_8N1, 16, 17);

  timer.setInterval(5000L, sendToBlynk);       // live view every 5 s
}

void loop() {
  Blynk.run();
  timer.run();
  readOximeter();
  readTemperature();
  readRoom();
  readBP();
  Serial.printf("HR %.0f  SpO2 %.0f  Temp %.1f  BP %.0f/%.0f  RR %.0f  Room %.1fC %.0f%%\n",
                lastHR, lastSpO2, lastTemp, lastSys, lastDia, lastRR, roomT, roomH);

  if (millis() - lastTs >= TS_INTERVAL) {
    lastTs = millis();
    sendToThingSpeak();
  }
}
