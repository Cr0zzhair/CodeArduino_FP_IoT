// WiFi dan token Blynk diambil dari config.h (satu folder dengan sketch ini).
// config.h wajib di-include paling atas karena BLYNK_TEMPLATE_ID harus
// terdefinisi sebelum BlynkSimpleEsp32.h.
#include "config.h"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_BME280.h>
#include <math.h>
#include <Preferences.h>

// ========================================
// KONFIGURASI PIN PCB
// ========================================

#define SDA_PIN 6
#define SCL_PIN 7

#define TGS2600_CHANNEL 0
#define TGS2602_CHANNEL 1
#define TGS822_CHANNEL 2

// ========================================
// KONFIGURASI POMPA
// ========================================
// Pompa terpasang di relay bawaan PCB.
// Pin relay dan jenis relay (aktif HIGH/LOW) diatur dari WEBSITE
// (Pengaturan -> Perangkat & Pompa) dan disimpan permanen di memori ESP32,
// jadi tidak perlu upload ulang. Nilai di bawah hanya bawaan awal.

#define PUMP_PIN 10   // relay PCB (sama dengan RoNose PCB V1.0: RELAY_PIN = 10)
const bool PUMP_ACTIVE_HIGH = true;
bool pumpActiveHigh = PUMP_ACTIVE_HIGH;
Preferences prefs;

// Pin yang aman dicoba di ESP32-C3 (tanpa I2C 6/7, USB 18/19, flash 11-17).
const int PUMP_CANDIDATE_PINS[] = {0, 1, 2, 3, 4, 5, 8, 9, 10, 20, 21};
int pumpPin = PUMP_PIN;

// Pengaman: pompa mati sendiri jika tidak ada perintah "PUMP ON" lagi
// selama waktu ini (mis. backend/website ditutup saat pompa menyala).
// Website mengirim ulang "PUMP ON" tiap 20 detik selama pompa dipakai.
const unsigned long PUMP_SAFETY_TIMEOUT = 90000;

// ========================================
// KONFIGURASI INTERVAL
// ========================================

const unsigned long SAMPLE_INTERVAL = 1000;
const unsigned long BLYNK_INTERVAL = 30000;

const int BASELINE_COUNT = 30;
const int TEST_COUNT = 60;

// ========================================
// INISIALISASI SENSOR
// ========================================

Adafruit_ADS1115 ads;
Adafruit_BME280 bme;

bool adsReady = false;
bool bmeReady = false;
bool baseOK = false;

float v[3] = {NAN, NAN, NAN};
float base[3];
float sum[3];

float t = NAN;
float h = NAN;
float p = NAN;

unsigned long captured = 0;

int mode = 0;
int n = 0;

bool pumpOn = false;
unsigned long pumpLastCommand = 0;

String line;

// ========================================
// BME280 (mode forced, tanpa blocking)
// ========================================
// Masalah sebelumnya: kalau BME280 tidak benar-benar mengukur (tertidur /
// ter-reset karena tegangan turun saat relay pompa menyala), registernya
// berisi nilai bawaan 0x800000. Library Adafruit v2.3.0 tetap menghitungnya
// sehingga muncul angka palsu yang selalu sama (22.43 C / 76.38 % / 659.38 hPa).
// Sekarang: tiap detik sensor diperintah mengukur 1x (forced), hasilnya dibaca
// detik berikutnya, data bawaan/tidak masuk akal dibuang (nan), dan sensor
// diinisialisasi ulang otomatis bila terus gagal.

uint8_t bmeAddr = 0;
int bmeBadCount = 0;
unsigned long bmeLastInit = 0;

bool bmeWrite8(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(bmeAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

int32_t bmeRead(uint8_t reg, uint8_t len) {
  Wire.beginTransmission(bmeAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(bmeAddr, len) != len) return -1;
  int32_t value = 0;
  for (uint8_t i = 0; i < len; i++) value = (value << 8) | Wire.read();
  return value;
}

void bmeTrigger() {
  // ctrl_meas: oversampling suhu x1, tekanan x1, mode forced (0x25)
  bmeWrite8(0xF4, 0x25);
}

bool bmeInit() {
  bmeLastInit = millis();
  bmeReady = false;
  for (uint8_t addr : {(uint8_t)0x76, (uint8_t)0x77}) {
    if (bme.begin(addr, &Wire)) {
      bmeAddr = addr;
      bmeReady = true;
      break;
    }
  }
  if (!bmeReady) return false;
  bme.setSampling(
    Adafruit_BME280::MODE_FORCED,
    Adafruit_BME280::SAMPLING_X1,   // suhu
    Adafruit_BME280::SAMPLING_X1,   // tekanan
    Adafruit_BME280::SAMPLING_X1,   // kelembapan
    Adafruit_BME280::FILTER_OFF
  );
  bmeBadCount = 0;
  delay(15);         // tunggu pengukuran pertama (~10 ms)
  return true;
}

void readBme() {
  t = h = p = NAN;

  if (!bmeReady) {
    // Coba sambungkan ulang tiap 10 detik
    if (millis() - bmeLastInit >= 10000 && bmeInit()) {
      Serial.printf("# BME280: OK (terhubung ulang di 0x%02X)\n", bmeAddr);
    }
    return;
  }

  int32_t rawT = bmeRead(0xFA, 3);
  bool valid = rawT >= 0 && rawT != 0x800000 && rawT != 0xFFFFFF;

  if (valid) {
    t = bme.readTemperature();
    h = bme.readHumidity();
    p = bme.readPressure() / 100.0F;
    valid = isfinite(t) && t > -40 && t < 85 &&
            isfinite(h) && h >= 0 && h <= 100 &&
            isfinite(p) && p > 300 && p < 1100;
  }

  if (valid) {
    bmeBadCount = 0;
  } else {
    t = h = p = NAN;
    if (++bmeBadCount >= 5) {
      bmeBadCount = 0;
      // Jangan inisialisasi ulang saat pompa menyala (hemat daya & tidak
      // mengganggu data), dan paling sering tiap 30 detik.
      if (!pumpOn && millis() - bmeLastInit >= 30000) {
        Serial.println("# BME280: tidak mengukur / data tidak wajar, inisialisasi ulang");
        bmeInit();
        return;
      }
    }
  }

  bmeTrigger();      // ukur untuk detik berikutnya
}

// ========================================
// KONTROL POMPA
// ========================================

bool isCandidatePin(int pin) {
  for (int c : PUMP_CANDIDATE_PINS) {
    if (c == pin) return true;
  }
  return false;
}

// Satu baris status yang dibaca website.
void printStatus() {
  Serial.printf("# STATUS pin=%d level=%s pump=%s ads=%d bme=%d\n",
    pumpPin, pumpActiveHigh ? "HIGH" : "LOW", pumpOn ? "ON" : "OFF",
    adsReady ? 1 : 0, bmeReady ? 1 : 0);
}

// ========================================
// PRIORITAS DAYA UNTUK RELAY & POMPA
// ========================================
// Semua komponen berbagi 5 V dari USB laptop (maks ~500 mA). Heater TGS
// terhubung langsung ke 5 V (tidak bisa diatur kode), jadi yang bisa
// dikurangi adalah WiFi ESP32 yang menarik lonjakan arus hingga ~300 mA.
// Saat relay/pompa menyala, WiFi & Blynk dimatikan dulu, baru relay diaktifkan.
// Data ke website lewat USB tetap jalan; hanya Blynk yang berhenti sementara.

bool wifiSuspended = false;

void radioOff() {
  if (wifiSuspended) return;
  wifiSuspended = true;
  Blynk.disconnect();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println("# POWER: WiFi dimatikan, daya diprioritaskan ke relay & pompa");
  delay(150);   // beri waktu tegangan 5 V stabil sebelum relay menarik arus
}

void radioOn() {
  if (!wifiSuspended) return;
  wifiSuspended = false;
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);   // non-blocking, Blynk menyambung lagi di loop
  Serial.println("# POWER: WiFi dinyalakan lagi");
}

void setPump(bool on, const char *reason) {
  if (on) radioOff();          // matikan beban WiFi dulu
  pumpOn = on;
  digitalWrite(pumpPin, (on == pumpActiveHigh) ? HIGH : LOW);
  if (on) pumpLastCommand = millis();
  // Baris ini dibaca website untuk mengetahui status pompa.
  Serial.printf("# PUMP: %s%s\n", on ? "ON" : "OFF", reason);
  if (!on) radioOn();          // pompa mati -> WiFi boleh menyala lagi
}

// ========================================
// PERINTAH SERIAL (dari Serial Monitor atau website)
// ========================================

void command(String s) {

  s.trim();
  s.toUpperCase();

  if (s.length() == 0) {
    return;
  }

  // Perintah pompa selalu diterima, termasuk saat pengujian berjalan.
  if (s == "PUMP ON") {
    if (pumpOn) {
      pumpLastCommand = millis();   // keepalive, jangan cetak ulang
    } else {
      setPump(true, "");
    }
    return;
  }

  if (s == "PUMP OFF") {
    setPump(false, "");
    return;
  }

  if (s == "PUMP STATUS") {
    Serial.printf("# PUMP: %s\n", pumpOn ? "ON" : "OFF");
    return;
  }

  if (s == "STATUS") {
    printStatus();
    return;
  }

  // Jenis relay: HIGH = menyala saat pin HIGH, LOW = menyala saat pin LOW.
  if (s == "PUMP LEVEL HIGH" || s == "PUMP LEVEL LOW") {
    if (pumpOn) {
      Serial.println("# Matikan pompa dulu sebelum mengganti jenis relay.");
      return;
    }
    pumpActiveHigh = (s == "PUMP LEVEL HIGH");
    prefs.putBool("pump_high", pumpActiveHigh);
    digitalWrite(pumpPin, pumpActiveHigh ? LOW : HIGH);   // pastikan mati
    Serial.printf("# PUMP LEVEL disimpan: %s\n", pumpActiveHigh ? "HIGH" : "LOW");
    printStatus();
    return;
  }

  // Coba satu pin selama 3 detik tanpa mengubah pin yang tersimpan.
  if (s.startsWith("PUMP TEST ")) {
    int pin = s.substring(10).toInt();
    if (!isCandidatePin(pin) || pumpOn || mode != 0) {
      Serial.println("# Pin tidak diizinkan atau pompa sedang menyala.");
      return;
    }
    radioOff();
    Serial.printf("# TEST GPIO %d ...\n", pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, pumpActiveHigh ? HIGH : LOW);
    delay(3000);
    digitalWrite(pin, pumpActiveHigh ? LOW : HIGH);
    if (pin != pumpPin) pinMode(pin, INPUT);
    Serial.printf("# TEST GPIO %d selesai\n", pin);
    radioOn();
    return;
  }

  // Cari pin relay: tiap pin kandidat dinyalakan 1,5 detik bergantian.
  if (s == "PUMP SCAN") {
    if (pumpOn || mode != 0) {
      Serial.println("# Matikan pompa / hentikan pengujian dulu.");
      return;
    }
    radioOff();
    Serial.println("# PUMP SCAN mulai. Dengarkan bunyi KLIK relay / lihat pompa.");
    for (int pin : PUMP_CANDIDATE_PINS) {
      Serial.printf("# SCAN GPIO %d ...\n", pin);
      pinMode(pin, OUTPUT);
      digitalWrite(pin, pumpActiveHigh ? HIGH : LOW);
      delay(1500);
      digitalWrite(pin, pumpActiveHigh ? LOW : HIGH);
      delay(700);
      if (pin != pumpPin) pinMode(pin, INPUT);
    }
    Serial.println("# PUMP SCAN selesai");
    radioOn();
    printStatus();
    return;
  }

  // Ganti pin pompa dan simpan permanen (tetap ada setelah reset).
  if (s.startsWith("PUMP PIN ")) {
    int pin = s.substring(9).toInt();
    if (!isCandidatePin(pin) || pumpOn) {
      Serial.println("# Pin tidak diizinkan atau pompa sedang menyala.");
      return;
    }
    pinMode(pumpPin, INPUT);
    pumpPin = pin;
    pinMode(pumpPin, OUTPUT);
    digitalWrite(pumpPin, pumpActiveHigh ? LOW : HIGH);
    prefs.putInt("relay_pin", pumpPin);
    Serial.printf("# PUMP PIN disimpan: GPIO %d\n", pumpPin);
    printStatus();
    return;
  }

  // Pemeriksaan sensor
  if (s == "CHECK") {

    Serial.println("# SENSOR CHECK");

    Serial.println(
      adsReady ? "# ADS1115: OK" : "# ADS1115: ERROR"
    );

    Serial.println(
      bmeReady ? "# BME280: OK" : "# BME280: ERROR"
    );

    Serial.printf("# TGS2600: %.3f V\n", v[0]);
    Serial.printf("# TGS2602: %.3f V\n", v[1]);
    Serial.printf("# TGS822 : %.3f V\n", v[2]);
    Serial.printf("# POMPA  : %s (GPIO %d)\n", pumpOn ? "ON" : "OFF", pumpPin);

    return;
  }

  // Pemeriksaan pompa manual
  if (s == "PUMP CHECK") {

    Serial.println("# PUMP CHECK");
    Serial.println("# Ketik PUMP ON untuk menyalakan, PUMP OFF untuk mematikan.");
    Serial.println("# Periksa aliran udara pompa.");
    Serial.println("# Ketik PUMP OK jika berfungsi.");
    Serial.println("# Ketik PUMP FAIL jika gagal.");

    return;
  }

  if (s == "PUMP OK") {

    Serial.println("# PUMP CHECK: OK (MANUAL)");
    return;
  }

  if (s == "PUMP FAIL") {

    Serial.println("# PUMP CHECK: FAIL (MANUAL)");
    return;
  }

  // Menghentikan pengujian
  if (s == "STOP") {

    if (mode == 1) {
      baseOK = false;
    }

    mode = 0;

    Serial.println("# TEST STOPPED");
    Serial.println("# Monitoring tetap berjalan.");

    return;
  }

  if (mode != 0) {

    Serial.println("# Pengujian masih berlangsung.");
    return;
  }

  // Pengambilan baseline
  if (s == "BASELINE") {

    baseOK = false;
    n = 0;

    for (int i = 0; i < 3; i++) {
      sum[i] = 0;
    }

    mode = 1;
  }

  // Pengujian sampel dan recovery
  else if (
    s == "TEST KUNYIT" ||
    s == "TEST TEMULAWAK" ||
    s == "RECOVERY"
  ) {

    if (!baseOK) {

      Serial.println("# Jalankan BASELINE dahulu.");
      return;
    }

    n = 0;
    mode = 2;
  }

  else {

    Serial.println("# DAFTAR PERINTAH:");
    Serial.println("# CHECK");
    Serial.println("# PUMP ON");
    Serial.println("# PUMP OFF");
    Serial.println("# PUMP STATUS");
    Serial.println("# STATUS");
    Serial.println("# PUMP TEST <nomor>");
    Serial.println("# PUMP LEVEL HIGH / PUMP LEVEL LOW");
    Serial.println("# PUMP SCAN");
    Serial.println("# PUMP PIN <nomor>");
    Serial.println("# PUMP CHECK");
    Serial.println("# PUMP OK");
    Serial.println("# PUMP FAIL");
    Serial.println("# BASELINE");
    Serial.println("# TEST KUNYIT");
    Serial.println("# TEST TEMULAWAK");
    Serial.println("# RECOVERY");
    Serial.println("# STOP");

    return;
  }

  Serial.println("# START " + s);
}

// ========================================
// PEMBACAAN SENSOR
// ========================================

void readSensors(unsigned long now) {

  captured = now;

  if (adsReady) {

    v[0] = ads.computeVolts(
      ads.readADC_SingleEnded(TGS2600_CHANNEL)
    );

    v[1] = ads.computeVolts(
      ads.readADC_SingleEnded(TGS2602_CHANNEL)
    );

    v[2] = ads.computeVolts(
      ads.readADC_SingleEnded(TGS822_CHANNEL)
    );
  }

  readBme();

  // Output CSV untuk website lokal (satu baris utuh)

  Serial.printf(
    "%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
    captured / 1000.0,
    v[0],
    v[1],
    v[2],
    t,
    h,
    p
  );

  if (mode == 0) {
    return;
  }

  // Validasi pembacaan sensor gas

  if (
    !isfinite(v[0]) ||
    !isfinite(v[1]) ||
    !isfinite(v[2])
  ) {

    if (mode == 1) {
      baseOK = false;
    }

    mode = 0;

    Serial.println("# SENSOR ERROR");
    Serial.println("# Pengujian dihentikan.");

    return;
  }

  n++;

  // ======================================
  // BASELINE
  // ======================================

  if (mode == 1) {

    for (int i = 0; i < 3; i++) {
      sum[i] += v[i];
    }

    Serial.printf(
      "# BASELINE PROGRESS: %d/%d\n",
      n,
      BASELINE_COUNT
    );

    if (n >= BASELINE_COUNT) {

      for (int i = 0; i < 3; i++) {
        base[i] = sum[i] / BASELINE_COUNT;
      }

      baseOK = true;
      mode = 0;

      Serial.println("# BASELINE DONE");
      Serial.printf("# BASELINE TGS2600: %.3f V\n", base[0]);
      Serial.printf("# BASELINE TGS2602: %.3f V\n", base[1]);
      Serial.printf("# BASELINE TGS822: %.3f V\n", base[2]);
    }
  }

  // ======================================
  // PENGUJIAN RESPONS SAMPEL
  // ======================================

  else if (mode == 2) {

    float delta2600 = v[0] - base[0];
    float delta2602 = v[1] - base[1];
    float delta822 = v[2] - base[2];

    Serial.printf(
      "# DELTA_V: %.3f,%.3f,%.3f\n",
      delta2600,
      delta2602,
      delta822
    );

    Serial.printf(
      "# TEST PROGRESS: %d/%d\n",
      n,
      TEST_COUNT
    );

    if (n >= TEST_COUNT) {

      mode = 0;

      Serial.println("# TEST DONE");
      Serial.println("# Pengujian selesai.");
    }
  }
}

// ========================================
// PENGIRIMAN DATA KE BLYNK
// ========================================

void sendToBlynk() {

  if (!Blynk.connected()) {
    return;
  }

  if (isfinite(v[0])) Blynk.virtualWrite(V0, v[0]);
  if (isfinite(v[1])) Blynk.virtualWrite(V1, v[1]);
  if (isfinite(t))    Blynk.virtualWrite(V2, t);
  if (isfinite(h))    Blynk.virtualWrite(V3, h);
  if (isfinite(p))    Blynk.virtualWrite(V4, p);
  Blynk.virtualWrite(V5, captured / 1000);
  if (isfinite(v[2])) Blynk.virtualWrite(V6, v[2]);
}

// ========================================
// SETUP
// ========================================

void setup() {

  // Ambil pengaturan pompa yang disimpan dari website
  prefs.begin("herbal", false);
  pumpActiveHigh = prefs.getBool("pump_high", PUMP_ACTIVE_HIGH);
  pumpPin = prefs.getInt("relay_pin", PUMP_PIN);
  if (!isCandidatePin(pumpPin)) pumpPin = PUMP_PIN;

  // Pompa dipastikan mati sejak awal
  pinMode(pumpPin, OUTPUT);
  digitalWrite(pumpPin, pumpActiveHigh ? LOW : HIGH);

  Serial.begin(115200);

  delay(2000);

  Serial.println("# ========================");
  Serial.println("# HERBAL SENSE");
  Serial.println("# PUMP & SENSOR TEST");
  Serial.println("# FP IoT KELOMPOK 1");
  Serial.println("# ========================");

  // Inisialisasi I2C

  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(50);

  // Inisialisasi ADS1115

  adsReady = ads.begin(0x48, &Wire);

  if (adsReady) {
    ads.setGain(GAIN_TWOTHIRDS);
    Serial.println("# ADS1115: OK");
  } else {
    Serial.println("# ADS1115: NOT DETECTED");
  }

  // Inisialisasi BME280

  for (int i = 0; i < 3 && !bmeInit(); i++) {
    delay(100);
  }

  if (bmeReady) {
    Serial.printf("# BME280: OK (0x%02X, mode forced)\n", bmeAddr);
  } else {
    Serial.println("# BME280: NOT DETECTED");
  }

  // Inisialisasi WiFi

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Blynk.config(BLYNK_AUTH_TOKEN);

  Serial.println("# WiFi connecting...");

  Serial.printf("# PUMP CONTROL: GPIO %d\n", pumpPin);
  Serial.println("# PUMP: OFF");

  printStatus();
  Serial.println("# SYSTEM READY");
  Serial.println("# Tunggu hingga sensor stabil.");
  Serial.println("# Ketik CHECK untuk memulai.");

  // Header CSV

  Serial.println(
    "Uptime_s,TGS2600_V,TGS2602_V,TGS822_V,"
    "Temperature_C,Humidity_pct,Pressure_hPa"
  );
}

// ========================================
// LOOP UTAMA
// ========================================

void loop() {

  static unsigned long nextSample = millis();
  static unsigned long lastBlynk = 0;
  static unsigned long lastAttempt = 0;

  // Menerima perintah Serial Monitor / website

  while (Serial.available()) {

    char c = Serial.read();

    if (c == '\n') {
      command(line);
      line = "";
    } else if (c != '\r' && line.length() < 80) {
      line += c;
    }
  }

  unsigned long now = millis();

  // Pengaman pompa
  if (pumpOn && now - pumpLastCommand >= PUMP_SAFETY_TIMEOUT) {
    setPump(false, " (TIMEOUT)");
  }

  // Pembacaan sensor setiap 1 detik dengan jadwal tetap (tidak melar)

  if ((long)(now - nextSample) >= 0) {

    nextSample += SAMPLE_INTERVAL;

    // Kalau sempat macet lama, mulai jadwal baru
    if ((long)(now - nextSample) >= (long)SAMPLE_INTERVAL) {
      nextSample = now + SAMPLE_INTERVAL;
    }

    readSensors(now);
  }

  // Pengiriman data Blynk setiap 30 detik

  if (Blynk.connected()) {

    Blynk.run();

    if (now - lastBlynk >= BLYNK_INTERVAL) {
      lastBlynk = now;
      sendToBlynk();
    }
  }

  // Reconnect hanya saat tidak ada pengujian dan pompa mati,
  // karena reconnect bersifat blocking dan bisa mengganggu data 1 detik.

  else if (
    mode == 0 &&
    !pumpOn && !wifiSuspended &&
    now - lastAttempt >= 30000
  ) {

    lastAttempt = now;

    if (WiFi.status() == WL_CONNECTED) {
      Blynk.connect(800);
    } else {
      WiFi.reconnect();
    }
  }
}