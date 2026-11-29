/*
 * ЦЭ2727У-Е4 -> Zigbee (Zigbee2MQTT / Home Assistant), ESP32-C6 Super Mini.
 *
 * Считает вспышки светодиода "8000 imp/(kW*h)" на GPIO2 (датчик: фототранзистор/фотодиод + 2SC1815,
 * как в предыдущих скетчах), и отдаёт в Zigbee2MQTT / Home Assistant:
 *   - P   — мгновенная мощность, Вт (Analog Input, EP10)
 *   - P1  — энергия по дневному тарифу, кВт*ч (Analog Input, EP11)
 *   - P2  — энергия по ночному тарифу, кВт*ч (Analog Input, EP12)
 * и принимает из Home Assistant (через number-сущности Zigbee2MQTT, Analog Output):
 *   - "Текущее время" — минуты от полуночи 0..1439, для синхронизации часов платы (EP13)
 *   - "Начало дневного тарифа" — минуты от полуночи (EP14)
 *   - "Начало ночного тарифа" — минуты от полуночи (EP15)
 *   - "Импульсов на кВт*ч" — константа счётчика, по умолчанию 8000 (EP16)
 *   - "Задать энергию день (кВт*ч)"  — калибровка счётчика дневной энергии (EP17)
 *   - "Задать энергию ночь (кВт*ч)"  — калибровка счётчика ночной энергии (EP18)
 *
 * Мощность (EP10) вручную не задаётся — это вычисляемая величина, сама обнуляется
 * при отсутствии импульсов дольше тайм-аута.
 *
 * Приём импульсов: срабатывание сразу по переднему фронту (спад RX) + антидребезг по
 * минимальному интервалу между фронтами (GAP_US). Это та же схема, что в отдельном
 * диагностическом стенде, на котором подтверждён стабильный приём реальных импульсов
 * счётчика (ширина ~2.6-2.7 мс, период ~1.8 с при нагрузке ~250 Вт).
 *
 * Прошивка обновляется по Zigbee OTA (Zigbee2MQTT / Home Assistant).
 * Wi-Fi и ArduinoOTA полностью удалены для экономии flash-памяти.
 *
 * Формула мощности: P[Вт] = 3 600 000 / (impPerKwh * период_с). При impPerKwh=8000 это 450/период_с.
 * Часы работают как виртуальные (millis() от момента, когда вы последний раз задали время);
 * после перезагрузки платы их нужно снова задать через "Текущее время" в HA.
 * Энергия по тарифам и настройки сохраняются во флеш (NVS) и переживают перезагрузку.
 *
 * ===================== НАСТРОЙКА В ARDUINO IDE =====================
 *   Tools -> Board: ESP32C6 Dev Module (или плата Super Mini, если она есть в списке)
 *   Tools -> Zigbee mode: Zigbee ED (end device)
 *   Tools -> Partition Scheme: "Zigbee 4MB with spiffs" (там уже есть две OTA-партиции app0/app1)
 *   Tools -> Erase Flash: при самой первой прошивке — "Enable" (стереть содержимое Zigbee-NVRAM),
 *                          при последующих — "Disable", иначе Zigbee будет перепривязываться заново.
 *
 * Сопряжение: разрешите присоединение в Zigbee2MQTT ("Permit join"), устройство само найдётся
 * как "ЦЭ2727У-Е4 meter" (или под именем из setManufacturerAndModel).
 *
 * ===================== КОМАНДЫ В SERIAL (115200, Newline) =====================
 *   stat      — показать текущее состояние (вкл. мощность и счётчик импульсов)
 *   save      — сохранить во флеш прямо сейчас
 *   freset    — сбросить Zigbee к заводским настройкам (повторное сопряжение)
 */
#include <Arduino.h>
#ifndef ZIGBEE_MODE_ED
#error "Выберите Tools -> Zigbee mode -> Zigbee ED (end device)"
#endif
#include "Zigbee.h"
#include <Preferences.h>
#include "esp_timer.h"
#include "driver/gpio.h"

// ------------------------------------------------------------------ настройки
static const int PIN_RX = 2;              // выход приёмника (RX датчика)

#define EP_POWER      10
#define EP_DAY        11
#define EP_NIGHT      12
#define EP_CLOCK      13
#define EP_DAYSTART   14
#define EP_NIGHTSTART 15
#define EP_IMPCONST   16
#define EP_DAYSET     17
#define EP_NIGHTSET   18

// ------------------------------------------------------------------ Zigbee OTA configuration
#define OTA_UPGRADE_RUNNING_FILE_VERSION    0x01010300
#define OTA_UPGRADE_DOWNLOADED_FILE_VERSION 0x01010201
#define OTA_UPGRADE_HW_VERSION              0x0101
static const uint16_t OTA_MANUFACTURER = 0x1001;
static const uint16_t OTA_IMAGE_TYPE   = 0x1011;

// ------------------------------------------------------------------ состояние, сохраняемое во флеш
Preferences prefs;
static float    g_impPerKwh   = 8000.0f;
static double   g_dayKwh      = 0.0;
static double   g_nightKwh    = 0.0;
static uint16_t g_dayStartMin   = 7 * 60;     // 07:00 по умолчанию
static uint16_t g_nightStartMin = 23 * 60;    // 23:00 по умолчанию

// ------------------------------------------------------------------ мощность (глобально, для stat)
static volatile float g_lastWatts = 0;

// ------------------------------------------------------------------ виртуальные часы
static uint32_t g_clockBaseMin   = 0;         // минута суток на момент последней синхронизации
static uint32_t g_clockBaseMs    = 0;         // millis() в этот момент

static uint32_t currentMinuteOfDay() {
  uint32_t elapsedMin = (millis() - g_clockBaseMs) / 60000UL;
  return (g_clockBaseMin + elapsedMin) % 1440UL;
}

static bool isDaytime(uint32_t minuteOfDay, uint16_t dayStart, uint16_t nightStart) {
  if (dayStart == nightStart) return true;
  if (dayStart < nightStart) {
    return minuteOfDay >= dayStart && minuteOfDay < nightStart;
  } else {
    return !(minuteOfDay >= nightStart && minuteOfDay < dayStart);
  }
}

// ------------------------------------------------------------------ приёмник импульсов (прерывание)
// Та же проверенная схема, что в диагностическом стенде: импульс засчитывается сразу
// по переднему фронту (спад RX), а интервал короче GAP_US от предыдущего спада
// отбрасывается как дребезг.
static const uint32_t GAP_US = 3000;

volatile uint32_t g_pulses   = 0;
volatile uint32_t g_fallUs   = 0;
volatile uint32_t g_periodUs = 0;
volatile bool     g_low      = false;
volatile bool     g_newPulse = false;

void IRAM_ATTR onEdge() {
  uint32_t now = (uint32_t)esp_timer_get_time();
  if (gpio_get_level((gpio_num_t)PIN_RX) == 0) {          // спад: вспышка началась
    if (g_fallUs != 0 && (now - g_fallUs) < GAP_US) { g_low = false; return; }  // дребезг
    g_periodUs = g_fallUs ? (now - g_fallUs) : 0;
    g_fallUs = now;
    g_pulses++;
    g_newPulse = true;
    g_low = true;
  } else if (g_low) {                                      // подъём: вспышка закончилась
    g_low = false;
  }
}

// ------------------------------------------------------------------ Zigbee endpoints
ZigbeeAnalog zbPower(EP_POWER);
ZigbeeAnalog zbDay(EP_DAY);
ZigbeeAnalog zbNight(EP_NIGHT);
ZigbeeAnalog zbClock(EP_CLOCK);
ZigbeeAnalog zbDayStart(EP_DAYSTART);
ZigbeeAnalog zbNightStart(EP_NIGHTSTART);
ZigbeeAnalog zbImpConst(EP_IMPCONST);
ZigbeeAnalog zbDaySet(EP_DAYSET);
ZigbeeAnalog zbNightSet(EP_NIGHTSET);

// ------------------------------------------------------------------ Zigbee OTA state callback
volatile bool g_otaRunning = false;
static void onOTAStateChange(bool otaActive) {
  g_otaRunning = otaActive;
  if (otaActive) {
    Serial.println("Zigbee OTA: обновление началось");
  } else {
    Serial.println("Zigbee OTA: обновление завершено (или отменено)");
  }
}

// ------------------------------------------------------------------ обработчики Analog Output из HA
static void onSetClock(float minutesOfDay) {
  uint32_t m = ((uint32_t)minutesOfDay) % 1440UL;
  g_clockBaseMin = m;
  g_clockBaseMs = millis();
  Serial.printf("часы установлены: %02u:%02u\n", (unsigned)(m / 60), (unsigned)(m % 60));
}

static void onSetDayStart(float minutesOfDay) {
  g_dayStartMin = ((uint32_t)minutesOfDay) % 1440UL;
  prefs.putUShort("dayStart", g_dayStartMin);
  Serial.printf("начало дневного тарифа: %02u:%02u\n", g_dayStartMin / 60, g_dayStartMin % 60);
}

static void onSetNightStart(float minutesOfDay) {
  g_nightStartMin = ((uint32_t)minutesOfDay) % 1440UL;
  prefs.putUShort("nightStart", g_nightStartMin);
  Serial.printf("начало ночного тарифа: %02u:%02u\n", g_nightStartMin / 60, g_nightStartMin % 60);
}

static void onSetImpConst(float imp) {
  if (imp > 0) {
    g_impPerKwh = imp;
    prefs.putFloat("imp", g_impPerKwh);
    Serial.printf("imp/кВт*ч = %.0f\n", g_impPerKwh);
  }
}

static void onSetDayEnergy(float kwh) {
  if (kwh < 0) return;
  g_dayKwh = kwh;
  zbDay.setAnalogInput((float)g_dayKwh);
  zbDay.reportAnalogInput();
  prefs.putDouble("dayKwh", g_dayKwh);
  Serial.printf("день: энергия установлена вручную = %.4f кВт*ч\n", g_dayKwh);
}

static void onSetNightEnergy(float kwh) {
  if (kwh < 0) return;
  g_nightKwh = kwh;
  zbNight.setAnalogInput((float)g_nightKwh);
  zbNight.reportAnalogInput();
  prefs.putDouble("nightKwh", g_nightKwh);
  Serial.printf("ночь: энергия установлена вручную = %.4f кВт*ч\n", g_nightKwh);
}

// ------------------------------------------------------------------ сохранение/печать состояния
static void saveState() {
  prefs.putDouble("dayKwh", g_dayKwh);
  prefs.putDouble("nightKwh", g_nightKwh);
}

static void printStat() {
  uint32_t m = currentMinuteOfDay();
  Serial.printf("время %02u:%02u | день с %02u:%02u | ночь с %02u:%02u | imp/кВт*ч=%.0f\n",
                m / 60, m % 60, g_dayStartMin / 60, g_dayStartMin % 60,
                g_nightStartMin / 60, g_nightStartMin % 60, g_impPerKwh);
  Serial.printf("P1 (день) = %.4f кВт*ч | P2 (ночь) = %.4f кВт*ч | P (мощность) = %.2f Вт\n",
                g_dayKwh, g_nightKwh, g_lastWatts);
  noInterrupts();
  uint32_t pulses = g_pulses;
  uint32_t per = g_periodUs;
  bool low = g_low;
  interrupts();
  Serial.printf("всего импульсов с момента включения = %lu | последний период между импульсами = %lu мкс | RX сейчас=%d | low=%d\n",
                (unsigned long)pulses, (unsigned long)per, gpio_get_level((gpio_num_t)PIN_RX), low);
}

static void handleSerial(char *line) {
  char *cmd = strtok(line, " \r\n");
  if (!cmd) return;
  char *a1 = strtok(nullptr, " \r\n");
  char *a2 = strtok(nullptr, " \r\n");
  if (!strcmp(cmd, "stat")) printStat();
  else if (!strcmp(cmd, "save")) { saveState(); Serial.println("сохранено"); }
  else if (!strcmp(cmd, "freset")) { Serial.println("сброс Zigbee..."); delay(300); Zigbee.factoryReset(); }
  else Serial.println("команды: stat, save, freset");
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200);
  delay(1500);

  prefs.begin("meter", false);
  g_impPerKwh   = prefs.getFloat("imp", 8000.0f);
  g_dayKwh      = prefs.getDouble("dayKwh", 0.0);
  g_nightKwh    = prefs.getDouble("nightKwh", 0.0);
  g_dayStartMin   = prefs.getUShort("dayStart", 7 * 60);
  g_nightStartMin = prefs.getUShort("nightStart", 23 * 60);

  pinMode(PIN_RX, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_RX), onEdge, CHANGE);

  // -------- мощность, Вт (с Zigbee OTA-клиентом) --------
  zbPower.setManufacturerAndModel("DIY", "CE2727U-Meter");
  zbPower.addAnalogInput();
  zbPower.setAnalogInputApplication(ESP_ZB_ZCL_AI_POWER_IN_WATTS_CONSUMPTION);
  zbPower.setAnalogInputDescription("Power (W)");
  zbPower.setAnalogInputResolution(1);
  zbPower.setAnalogInputReporting(1, 60, 5);

  zbPower.addOTAClient(OTA_UPGRADE_RUNNING_FILE_VERSION,
                       OTA_UPGRADE_DOWNLOADED_FILE_VERSION,
                       OTA_UPGRADE_HW_VERSION,
                       OTA_MANUFACTURER,
                       OTA_IMAGE_TYPE);
  zbPower.onOTAStateChange(onOTAStateChange);

  // -------- энергия день/ночь, кВт*ч --------
  zbDay.addAnalogInput();
  zbDay.setAnalogInputDescription("Day tariff energy (kWh)");
  zbDay.setAnalogInputResolution(0.001f);
  zbDay.setAnalogInputReporting(5, 300, 0.001f);

  zbNight.addAnalogInput();
  zbNight.setAnalogInputDescription("Night tariff energy (kWh)");
  zbNight.setAnalogInputResolution(0.001f);
  zbNight.setAnalogInputReporting(5, 300, 0.001f);

  // -------- настраиваемые Analog Output: часы и границы тарифов --------
  zbClock.addAnalogOutput();
  zbClock.setAnalogOutputDescription("Set clock (minutes since midnight)");
  zbClock.setAnalogOutputResolution(1);
  zbClock.setAnalogOutputMinMax(0, 1439);
  zbClock.onAnalogOutputChange(onSetClock);

  zbDayStart.addAnalogOutput();
  zbDayStart.setAnalogOutputDescription("Day tariff start (minutes since midnight)");
  zbDayStart.setAnalogOutputResolution(1);
  zbDayStart.setAnalogOutputMinMax(0, 1439);
  zbDayStart.onAnalogOutputChange(onSetDayStart);

  zbNightStart.addAnalogOutput();
  zbNightStart.setAnalogOutputDescription("Night tariff start (minutes since midnight)");
  zbNightStart.setAnalogOutputResolution(1);
  zbNightStart.setAnalogOutputMinMax(0, 1439);
  zbNightStart.onAnalogOutputChange(onSetNightStart);

  zbImpConst.addAnalogOutput();
  zbImpConst.setAnalogOutputDescription("Meter constant (imp per kWh)");
  zbImpConst.setAnalogOutputResolution(1);
  zbImpConst.setAnalogOutputMinMax(1, 100000);
  zbImpConst.onAnalogOutputChange(onSetImpConst);

  // -------- калибровка накопленной энергии день/ночь --------
  zbDaySet.addAnalogOutput();
  zbDaySet.setAnalogOutputDescription("Set day tariff energy (kWh)");
  zbDaySet.setAnalogOutputResolution(0.001f);
  zbDaySet.setAnalogOutputMinMax(0, 100000);
  zbDaySet.onAnalogOutputChange(onSetDayEnergy);

  zbNightSet.addAnalogOutput();
  zbNightSet.setAnalogOutputDescription("Set night tariff energy (kWh)");
  zbNightSet.setAnalogOutputResolution(0.001f);
  zbNightSet.setAnalogOutputMinMax(0, 100000);
  zbNightSet.onAnalogOutputChange(onSetNightEnergy);

  Zigbee.addEndpoint(&zbPower);
  Zigbee.addEndpoint(&zbDay);
  Zigbee.addEndpoint(&zbNight);
  Zigbee.addEndpoint(&zbClock);
  Zigbee.addEndpoint(&zbDayStart);
  Zigbee.addEndpoint(&zbNightStart);
  Zigbee.addEndpoint(&zbImpConst);
  Zigbee.addEndpoint(&zbDaySet);
  Zigbee.addEndpoint(&zbNightSet);

  Serial.println("Запускаю Zigbee...");
  if (!Zigbee.begin()) {
    Serial.println("Zigbee не запустился, перезагрузка...");
    delay(1000);
    ESP.restart();
  }
  Serial.print("Подключение к сети Zigbee");
  while (!Zigbee.connected()) { Serial.print("."); delay(200); }
  Serial.println(" подключено");

  zbClock.setAnalogOutput(0);
  zbDayStart.setAnalogOutput(g_dayStartMin);
  zbNightStart.setAnalogOutput(g_nightStartMin);
  zbImpConst.setAnalogOutput(g_impPerKwh);
  zbDaySet.setAnalogOutput((float)g_dayKwh);
  zbNightSet.setAnalogOutput((float)g_nightKwh);
  zbDay.setAnalogInput((float)g_dayKwh);
  zbNight.setAnalogInput((float)g_nightKwh);
  zbDay.reportAnalogInput();
  zbNight.reportAnalogInput();

  Serial.println("Задайте время через number-сущность \"Set clock\" в Home Assistant/Z2M.");
}

void loop() {
  // ---- ввод serial-команд ----
  static char buf[64]; static size_t n = 0; static uint32_t lastRx = 0;
  while (Serial.available()) {
    char c = Serial.read(); lastRx = millis();
    if (c == '\n' || c == '\r') { if (n) { buf[n] = 0; handleSerial(buf); n = 0; } }
    else if (n < sizeof(buf) - 1) buf[n++] = c;
  }
  if (n && millis() - lastRx > 300) { buf[n] = 0; handleSerial(buf); n = 0; }

  // ---- новый импульс: обновить мощность и энергию по тарифу ----
  static uint32_t lastPulseMs = 0;
  if (g_newPulse) {
    noInterrupts();
    uint32_t per = g_periodUs;
    g_newPulse = false;
    interrupts();

    uint32_t mod = currentMinuteOfDay();
    double addKwh = 1.0 / g_impPerKwh;
    if (isDaytime(mod, g_dayStartMin, g_nightStartMin)) {
      g_dayKwh += addKwh;
      zbDay.setAnalogInput((float)g_dayKwh);
      zbDay.reportAnalogInput();
    } else {
      g_nightKwh += addKwh;
      zbNight.setAnalogInput((float)g_nightKwh);
      zbNight.reportAnalogInput();
    }

    if (per > 0) {
      g_lastWatts = 3600000.0f / (g_impPerKwh * (per / 1e6f));
      zbPower.setAnalogInput(g_lastWatts);
      zbPower.reportAnalogInput();
    }
    lastPulseMs = millis();
  }

  // ---- мощность падает в 0, если вспышек долго нет ----
  if (g_lastWatts > 0) {
    uint32_t silentMs = millis() - lastPulseMs;
    uint32_t expectedMs = (uint32_t)(3600000000.0f / (g_impPerKwh * g_lastWatts));
    uint32_t timeoutMs = expectedMs > 0 ? min(expectedMs * 3, 120000UL) : 30000UL;
    if (silentMs > timeoutMs) {
      g_lastWatts = 0;
      zbPower.setAnalogInput(0);
      zbPower.reportAnalogInput();
    }
  }

  // ---- сохранение во флеш раз в 5 минут ----
  static uint32_t lastSave = 0;
  if (millis() - lastSave > 300000UL) { saveState(); lastSave = millis(); }
}