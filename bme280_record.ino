// XIAO nRF52840 + BME280 + I2C液晶 + Bluetooth
// 今日の最高・最低 (温度/湿度) をXIAO側で記録する版
// ※ 電源を切ると記録は消えます。日付の切り替えは、Webページが送る時刻で行います。
#include <ArduinoBLE.h>
#include <Wire.h>
#include <Adafruit_BME280.h>

Adafruit_BME280 bme;
bool sensorOK = false;

BLEService uart("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLECharacteristic rx("6E400002-B5A3-F393-E0A9-E50E24DCCA9E",
                     BLEWrite | BLEWriteWithoutResponse, 20);
BLEStringCharacteristic tx("6E400003-B5A3-F393-E0A9-E50E24DCCA9E",
                           BLENotify, 20);

// ---- 今日の最高・最低 ----
float tMin, tMax, hMin, hMax;
bool hasStats = false;

void resetStats() { hasStats = false; }

void updateStats(float t, float h) {
  if (!hasStats) {
    tMin = tMax = t;
    hMin = hMax = h;
    hasStats = true;
    return;
  }
  if (t < tMin) tMin = t;
  if (t > tMax) tMax = t;
  if (h < hMin) hMin = h;
  if (h > hMax) hMax = h;
}

// ---- 時計 (Webページから時刻をもらう) ----
bool timeSynced = false;
uint64_t localMs = 0;      // 現地時間のミリ秒 (1970年からの経過)
uint32_t lastMs = 0;
long lastDay = -1;

void advanceClock() {
  uint32_t now = millis();
  localMs += (uint32_t)(now - lastMs);
  lastMs = now;
}

long currentDay() {
  return (long)(localMs / 86400000ULL);
}

void checkTimeMessage() {
  if (!rx.written()) return;
  int n = rx.valueLength();
  if (n > 20) n = 20;
  char buf[24];
  memcpy(buf, rx.value(), n);
  buf[n] = 0;
  if (buf[0] != 'T') return;

  unsigned long epoch = 0;
  long tz = 0;
  if (sscanf(buf + 1, "%lu,%ld", &epoch, &tz) < 1) return;

  advanceClock();
  localMs = ((uint64_t)((int64_t)epoch + tz)) * 1000ULL;
  lastMs = millis();
  long day = currentDay();
  if (lastDay >= 0 && day != lastDay) resetStats();   // 日付が変わっていたら
  lastDay = day;
  timeSynced = true;
}

// ---- VPD (空気の乾きやすさ, kPa) と、液晶に出す短い判定 ----
float calcVpd(float t, float h) {
  float svp = 0.6108 * exp(17.27 * t / (t + 237.3));
  float v = svp * (1.0 - h / 100.0);
  return v < 0 ? 0 : v;
}

// 液晶は英数字のみ。Webページの判定と同じ考え方 (低温のときは湿度%で見る)
String lcdStatus(float t, float h, float v) {
  if (t < 0) return "FREEZE";
  if (t < 3) return "COLD!";
  if (t > 33) return "HOT!";
  if (t > 28) return "WARM!";
  if (h < 30) return "DRY!";
  if (t < 8) return h > 90 ? "WET!" : "";
  if (v < 0.3) return "WET!";
  if (v < 0.7) return "MOIST";
  if (v < 1.5) return "TARGET";
  if (v < 2.0) return "DRY";
  return "DRY!";
}

// ---- 液晶 ----
void lcdSend(uint8_t control, uint8_t value) {
  Wire.beginTransmission(0x3E);
  Wire.write(control);
  Wire.write(value);
  Wire.endTransmission();
  delay(2);
}

void lcdInit() {
  const uint8_t a[] = {0x38, 0x39, 0x14, 0x73, 0x56, 0x6C};
  for (uint8_t c : a) lcdSend(0x00, c);
  delay(200);
  const uint8_t b[] = {0x38, 0x01, 0x0C};
  for (uint8_t c : b) lcdSend(0x00, c);
}

void lcdLine(int row, String s) {
  while (s.length() < 16) s += ' ';
  lcdSend(0x00, row == 0 ? 0x80 : 0xC0);
  for (int i = 0; i < 16; i++) lcdSend(0x40, s[i]);
}

void send(String s) {          // 1回20文字まで
  Serial.println(s);
  tx.writeValue(s + "\n");
  delay(20);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  delay(100);
  lcdInit();
  sensorOK = bme.begin(0x76);
  lastMs = millis();

  if (BLE.begin()) {
    BLE.setLocalName("XIAO-TEST");
    BLE.setAdvertisedService(uart);
    uart.addCharacteristic(rx);
    uart.addCharacteristic(tx);
    BLE.addService(uart);
    BLE.advertise();
  }
}

void loop() {
  static unsigned long last = 0;

  BLE.poll();
  advanceClock();
  checkTimeMessage();

  if (millis() - last < 3000) return;
  last = millis();

  if (!sensorOK) {
    send("BME280 not found");
    lcdLine(0, "BME280 not found");
    sensorOK = bme.begin(0x76);
    return;
  }

  // 日付が変わったら記録をリセット
  if (timeSynced && currentDay() != lastDay) {
    resetStats();
    lastDay = currentDay();
  }

  float t = bme.readTemperature();
  float h = bme.readHumidity();
  updateStats(t, h);

  send("Temp: " + String(t, 1) + " C");
  send("Humi: " + String(h, 1) + " %");
  send("TR " + String(tMin, 1) + " " + String(tMax, 1));
  send("HR " + String(hMin, 1) + " " + String(hMax, 1));

  // 液晶: 1行目に温度と湿度、2行目にVPDと判定 (最高・最低は出さない)
  float v = calcVpd(t, h);
  String st = lcdStatus(t, h, v);
  lcdLine(0, "T:" + String(t, 1) + "C H:" + String(h, 1) + "%");
  lcdLine(1, String("VPD ") + String(v, 2) + (st.length() ? String(" ") + st : String("")));
}
