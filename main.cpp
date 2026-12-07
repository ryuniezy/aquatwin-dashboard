// AquaTwin v3 - pemantauan kekeruhan & otomatisasi pergantian air kolam lele
// Mode AUTO  : PANTAU -> BUANG (T1) -> ISI (T2) -> COOLDOWN -> PANTAU
// Mode MANUAL: pompa dikendalikan dari dashboard (maks 30 detik per penyalaan)
// Data & perintah lewat MQTT (JSON).
//
// Baru di v3 (digital twin):
//  - Model level air dihitung di ESP32 dari lama nyala pompa x debit, lalu dikirim
//    ke dashboard. Semua dashboard melihat angka yang sama, tidak ada yang hilang
//    walau dashboard ditutup, dan nilainya disimpan saat pompa berhenti.
//  - Model memengaruhi kendali: pompa buang ditahan bila estimasi level <= LEVEL_MIN_PCT,
//    pompa isi berhenti bila estimasi level >= LEVEL_MAX_PCT.
//  - Prediksi kekeruhan setelah siklus (model pencampuran) dan perbandingannya dengan
//    pembacaan sensor setelah cooldown, sebagai metrik akurasi model.

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Preferences.h>

// ===================== KONFIGURASI =====================
const char* WIFI_SSID = "Wokwi-GUEST";
const char* WIFI_PASS = "";

// IP broker.emqx.io (DNS simulator Wokwi bermasalah). Di WiFi asli boleh pakai "broker.emqx.io".
const char*    MQTT_HOST = "44.232.241.40";
const uint16_t MQTT_PORT = 1883;

// Harus sama persis dengan DEVICE_ID di dashboard.html
#define DEVICE_ID   "aquatwin-annisa-01"
#define TOPIC_BASE  "aquatwin/" DEVICE_ID
#define TOPIC_STATE  TOPIC_BASE "/state"
#define TOPIC_STATUS TOPIC_BASE "/status"
#define TOPIC_CMD    TOPIC_BASE "/cmd"

// Label sumber data, ikut terkirim ke dashboard & CSV. Ganti "perangkat-fisik" di hardware asli.
const char* SUMBER_DATA = "simulasi-wokwi";

// Pin (sesuai diagram.json)
#define PIN_ONEWIRE      4
#define PIN_TURBIDITY    34
#define PIN_POMPA_BUANG  18   // relay 1
#define PIN_POMPA_ISI    19   // relay 2 (LED merah di Wokwi ikut pin ini)
#define PIN_LED_HIJAU    5
#define PIN_BUZZER       12   // catatan: GPIO12 pin strapping, pindahkan di hardware asli

// Parameter proses (nilai demo; ganti setelah uji debit & kalibrasi)
const float    THRESHOLD_PERSEN   = 80.0;      // ambang kekeruhan (%)
const uint32_t T1_BUANG_MS        = 10000;     // durasi pompa buang (AUTO)
const uint32_t T2_ISI_MS          = 10000;     // durasi pompa isi (AUTO)
const uint32_t COOLDOWN_MS        = 30000;     // jeda setelah siklus
const uint32_t MANUAL_MAX_MS      = 30000;     // batas waktu pompa manual
const uint8_t  MAX_SIKLUS_PER_JAM = 3;         // batas pengaman
const uint8_t  JUMLAH_SAMPEL      = 5;         // rata-rata bergerak

// Parameter model digital twin (isi dari uji debit pompa & ukuran tangki)
const float TANK_VOLUME_L  = 20.0;    // volume tangki saat penuh (L)
const float FLOW_BUANG_LPM = 2.0;     // debit pompa buang (L/menit)
const float FLOW_ISI_LPM   = 2.0;     // debit pompa isi (L/menit)
const float LEVEL_MIN_PCT  = 30.0;    // di bawah/sama dengan ini pompa buang ditahan
const float LEVEL_MAX_PCT  = 100.0;   // di atas/sama dengan ini pompa isi dihentikan
const float K_AIR_BERSIH   = 0.0;     // kekeruhan air pengganti (%), isi dari kalibrasi sensor

// Kalibrasi ADC -> persen. Potensiometer: 0..4095 -> 0..100 %.
const int ADC_JERNIH = 0;
const int ADC_KERUH  = 4095;

// ===================== OBJEK =====================
LiquidCrystal_I2C lcd(0x27, 16, 2);   // diagram: lcd1602
OneWire oneWire(PIN_ONEWIRE);
DallasTemperature tempSensor(&oneWire);
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
Preferences prefs;

enum Phase { PANTAU, BUANG, ISI, COOLDOWN, MANUAL };
const char* PHASE_NAME[] = {"PANTAU", "BUANG", "ISI", "COOLDOWN", "MANUAL"};
enum Mode { MODE_AUTO, MODE_MANUAL };

// ===================== STATE =====================
Mode     mode = MODE_AUTO;
Phase    phase = PANTAU;
uint32_t phaseStart = 0;
uint32_t manualStartMs = 0;
bool     pumpBuang = false, pumpIsi = false;

float    sampel[JUMLAH_SAMPEL];
uint8_t  sampelIdx = 0;
bool     sampelSiap = false;
int      rawAvg = 0;
float    turbidity = 0;
float    temperature = NAN;

bool     manualStart = false;
bool     tertahan = false;          // ditahan oleh batas siklus per jam
bool     levelTahan = false;        // ditahan oleh model level (estimasi terlalu rendah)
uint32_t totalSiklus = 0;

uint32_t siklusMulai[MAX_SIKLUS_PER_JAM];
bool     siklusDipakai[MAX_SIKLUS_PER_JAM] = {false};

uint32_t lastAck = 0;
String   lastAckMsg = "";

uint32_t tSampel = 0, tTemp = 0, tLcd = 0, tPublish = 0, tReconnect = 0;
bool     publishNow = false;

// --- state model digital twin ---
double   levelPct = 100.0;          // estimasi level air (%)
double   volOutL = 0, volInL = 0;   // total air dibuang / diisi (L)
double   detikBuang = 0, detikIsi = 0;  // total lama nyala pompa (detik)
uint32_t tModel = 0;

// --- validasi prediksi per siklus ---
float    cycBefore = NAN;           // kekeruhan saat siklus mulai
float    cycPred = NAN;             // prediksi kekeruhan setelah cooldown
double   cycOutStart = 0;           // volume buang di awal siklus
uint32_t cycN = 0;                  // jumlah siklus yang sudah dibandingkan
float    lastBefore = NAN, lastPred = NAN, lastActual = NAN;   // hasil validasi terakhir

// ===================== MODEL DIGITAL TWIN =====================
void updateModel(uint32_t now) {
  uint32_t dt = now - tModel;
  tModel = now;
  if (dt == 0) return;
  double menit = dt / 60000.0;
  if (pumpBuang) {
    double v = FLOW_BUANG_LPM * menit;
    volOutL += v;
    detikBuang += dt / 1000.0;
    levelPct -= v / TANK_VOLUME_L * 100.0;
  }
  if (pumpIsi) {
    double v = FLOW_ISI_LPM * menit;
    volInL += v;
    detikIsi += dt / 1000.0;
    levelPct += v / TANK_VOLUME_L * 100.0;
  }
  if (levelPct < 0) levelPct = 0;
  if (levelPct > 100) levelPct = 100;
}

void simpanModel() {
  prefs.putDouble("level", levelPct);
  prefs.putDouble("volOut", volOutL);
  prefs.putDouble("volIn", volInL);
  prefs.putDouble("dtBuang", detikBuang);
  prefs.putDouble("dtIsi", detikIsi);
}

void muatModel() {
  levelPct   = prefs.getDouble("level", 100.0);
  volOutL    = prefs.getDouble("volOut", 0.0);
  volInL     = prefs.getDouble("volIn", 0.0);
  detikBuang = prefs.getDouble("dtBuang", 0.0);
  detikIsi   = prefs.getDouble("dtIsi", 0.0);
}

// Fraksi air yang diganti oleh satu siklus AUTO penuh (dibatasi oleh level minimum).
float fraksiSiklusNominal() {
  float vBuang = FLOW_BUANG_LPM * (T1_BUANG_MS / 60000.0f);
  float vBolehBuang = (float)(levelPct - LEVEL_MIN_PCT) / 100.0f * TANK_VOLUME_L;
  if (vBolehBuang < 0) vBolehBuang = 0;
  if (vBuang > vBolehBuang) vBuang = vBolehBuang;
  return constrain(vBuang / TANK_VOLUME_L, 0.0f, 1.0f);
}

// Model pencampuran: air keruh dibuang sebagian, diganti air bersih, lalu tercampur rata.
float prediksiKekeruhan(float kSebelum, float fraksi) {
  return (1.0f - fraksi) * kSebelum + fraksi * K_AIR_BERSIH;
}

// ===================== AKTUATOR =====================
// Dua pompa tidak pernah menyala bersamaan.
void setPumps(bool buang, bool isi) {
  updateModel(millis());             // catat durasi nyala sebelum status berubah
  bool tadinyaNyala = pumpBuang || pumpIsi;
  digitalWrite(PIN_POMPA_BUANG, LOW);
  digitalWrite(PIN_POMPA_ISI, LOW);
  if (buang && !isi) digitalWrite(PIN_POMPA_BUANG, HIGH);
  if (isi && !buang) digitalWrite(PIN_POMPA_ISI, HIGH);
  pumpBuang = buang && !isi;
  pumpIsi   = isi && !buang;
  if (tadinyaNyala && !pumpBuang && !pumpIsi) simpanModel();
}

void gantiFase(Phase p, uint32_t now) {
  phase = p;
  phaseStart = now;
  switch (p) {
    case BUANG: setPumps(true, false);  break;
    case ISI:   setPumps(false, true);  break;
    default:    setPumps(false, false); break;
  }
  publishNow = true;
  Serial.printf("[FASE] %s\n", PHASE_NAME[p]);
}

// ===================== BATAS SIKLUS PER JAM =====================
uint8_t siklusJamTerakhir(uint32_t now) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < MAX_SIKLUS_PER_JAM; i++)
    if (siklusDipakai[i] && (now - siklusMulai[i]) < 3600000UL) n++;
  return n;
}

void catatSiklus(uint32_t now) {
  for (uint8_t i = 0; i < MAX_SIKLUS_PER_JAM; i++) {
    if (!siklusDipakai[i] || (now - siklusMulai[i]) >= 3600000UL) {
      siklusDipakai[i] = true;
      siklusMulai[i] = now;
      break;
    }
  }
  totalSiklus++;
}

// ===================== SENSOR =====================
void bacaKekeruhan() {
  int raw = analogRead(PIN_TURBIDITY);
  float persen = (float)(raw - ADC_JERNIH) * 100.0f / (ADC_KERUH - ADC_JERNIH);
  persen = constrain(persen, 0.0f, 100.0f);

  sampel[sampelIdx] = persen;
  sampelIdx = (sampelIdx + 1) % JUMLAH_SAMPEL;
  if (sampelIdx == 0) sampelSiap = true;

  uint8_t n = sampelSiap ? JUMLAH_SAMPEL : sampelIdx;
  if (n == 0) return;
  float sum = 0;
  for (uint8_t i = 0; i < n; i++) sum += sampel[i];
  turbidity = sum / n;
  rawAvg = raw;
}

void bacaSuhu() {
  float t = tempSensor.getTempCByIndex(0);
  temperature = (t == DEVICE_DISCONNECTED_C) ? NAN : t;
  tempSensor.requestTemperatures();   // konversi berikutnya (non-blocking)
}

// ===================== DURASI FASE =====================
uint32_t durasiFaseMs() {
  switch (phase) {
    case BUANG:    return T1_BUANG_MS;
    case ISI:      return T2_ISI_MS;
    case COOLDOWN: return COOLDOWN_MS;
    case MANUAL:   return MANUAL_MAX_MS;
    default:       return 0;
  }
}

uint32_t sisaDetik(uint32_t now) {
  if (phase == PANTAU) return 0;
  if (phase == MANUAL && !pumpBuang && !pumpIsi) return 0;
  uint32_t start = (phase == MANUAL) ? manualStartMs : phaseStart;
  uint32_t total = durasiFaseMs();
  uint32_t lama = now - start;
  return lama >= total ? 0 : (total - lama + 999) / 1000;
}

// ===================== MESIN STATUS =====================
void mulaiSiklus(uint32_t now) {
  tertahan = false;
  levelTahan = false;
  manualStart = false;
  catatSiklus(now);
  cycBefore = turbidity;            // titik awal untuk prediksi
  cycOutStart = volOutL;
  cycPred = NAN;
  tone(PIN_BUZZER, 1000, 200);
  gantiFase(BUANG, now);
}

void selesaiIsi(uint32_t now) {
  // Prediksi kekeruhan setelah cooldown dari volume yang benar-benar dibuang di siklus ini.
  if (!isnan(cycBefore)) {
    float fraksi = constrain((float)((volOutL - cycOutStart) / TANK_VOLUME_L), 0.0f, 1.0f);
    cycPred = prediksiKekeruhan(cycBefore, fraksi);
    Serial.printf("[TWIN] prediksi kekeruhan setelah cooldown: %.1f%% (air diganti %.1f%%)\n",
                  cycPred, fraksi * 100.0f);
  }
  gantiFase(COOLDOWN, now);
}

void jalankanMesinStatus(uint32_t now) {
  updateModel(now);
  digitalWrite(PIN_LED_HIJAU, (turbidity <= THRESHOLD_PERSEN) ? HIGH : LOW);

  if (mode == MODE_MANUAL) {
    // Pengaman: tanpa sensor level, pompa manual mati otomatis.
    if ((pumpBuang || pumpIsi) && (now - manualStartMs) >= MANUAL_MAX_MS) {
      setPumps(false, false);
      publishNow = true;
      Serial.println("[MANUAL] batas waktu tercapai, pompa dimatikan");
    } else if (pumpBuang && levelPct <= LEVEL_MIN_PCT) {
      setPumps(false, false);
      publishNow = true;
      Serial.println("[TWIN] level estimasi minimum, pompa buang dimatikan");
    } else if (pumpIsi && levelPct >= LEVEL_MAX_PCT) {
      setPumps(false, false);
      publishNow = true;
      Serial.println("[TWIN] tangki penuh (estimasi), pompa isi dimatikan");
    }
    return;
  }

  uint32_t lama = now - phaseStart;
  switch (phase) {
    case PANTAU: {
      bool lewat = sampelSiap && turbidity > THRESHOLD_PERSEN;
      if (lewat || manualStart) {
        if (levelPct <= LEVEL_MIN_PCT) {
          if (!levelTahan) {
            publishNow = true;
            Serial.println("[TWIN] siklus ditahan: level air estimasi terlalu rendah");
          }
          levelTahan = true;
          manualStart = false;
        } else if (siklusJamTerakhir(now) < MAX_SIKLUS_PER_JAM) {
          mulaiSiklus(now);
        } else {
          if (!tertahan) publishNow = true;
          tertahan = true;
          manualStart = false;
        }
      } else {
        tertahan = false;
        levelTahan = false;
      }
      break;
    }
    case BUANG:
      if (levelPct <= LEVEL_MIN_PCT) {
        Serial.println("[TWIN] level estimasi minimum, buang dihentikan lebih awal");
        gantiFase(ISI, now);
      } else if (lama >= T1_BUANG_MS) {
        gantiFase(ISI, now);
      }
      break;
    case ISI:
      if (lama >= T2_ISI_MS || levelPct >= LEVEL_MAX_PCT) selesaiIsi(now);
      break;
    case COOLDOWN:
      if (lama >= COOLDOWN_MS) {
        if (!isnan(cycPred)) {
          lastBefore = cycBefore;
          lastPred = cycPred;
          lastActual = turbidity;
          cycN++;
          Serial.printf("[TWIN] siklus #%lu: prediksi %.1f%% | aktual %.1f%% | selisih %.1f poin\n",
                        (unsigned long)cycN, lastPred, lastActual, lastActual - lastPred);
          cycBefore = NAN;
          cycPred = NAN;
        }
        gantiFase(PANTAU, now);
      }
      break;
    default: break;
  }
}

// ===================== PERINTAH DARI DASHBOARD =====================
void setAck(uint32_t id, const char* msg) {
  lastAck = id;
  lastAckMsg = msg;
  publishNow = true;
  Serial.printf("[CMD] #%lu %s\n", (unsigned long)id, msg);
}

void onMqtt(char* topic, byte* payload, unsigned int len) {
  uint32_t now = millis();
  updateModel(now);
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, (const char*)payload, len);
  if (err) {
    // Kompatibel dengan perintah teks lama: "start"
    String msg;
    for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
    msg.trim();
    msg.toLowerCase();
    if (msg == "start" && mode == MODE_AUTO && phase == PANTAU) manualStart = true;
    return;
  }

  const char* cmd = doc["cmd"] | "";
  uint32_t id = doc["id"].as<uint32_t>();

  if (strcmp(cmd, "mode") == 0) {
    const char* v = doc["value"] | "";
    manualStart = false;
    if (strcmp(v, "manual") == 0) {
      mode = MODE_MANUAL;
      gantiFase(MANUAL, now);
      setAck(id, "ok: mode MANUAL aktif");
    } else if (strcmp(v, "auto") == 0) {
      mode = MODE_AUTO;
      tertahan = false;
      levelTahan = false;
      gantiFase(PANTAU, now);
      setAck(id, "ok: mode AUTO aktif");
    } else {
      setAck(id, "ditolak: mode tidak dikenal");
    }

  } else if (strcmp(cmd, "pump") == 0) {
    if (mode != MODE_MANUAL) {
      setAck(id, "ditolak: ubah ke mode MANUAL dulu");
      return;
    }
    const char* target = doc["target"] | "";
    bool on = doc["state"] | false;
    if (strcmp(target, "buang") == 0) {
      if (on && levelPct <= LEVEL_MIN_PCT) { setAck(id, "ditolak: level air estimasi terlalu rendah"); return; }
      if (on) { setPumps(true, false); manualStartMs = now; }
      else    { setPumps(false, pumpIsi); }
      setAck(id, on ? "ok: pompa buang ON" : "ok: pompa buang OFF");
    } else if (strcmp(target, "isi") == 0) {
      if (on && levelPct >= LEVEL_MAX_PCT) { setAck(id, "ditolak: tangki penuh (estimasi)"); return; }
      if (on) { setPumps(false, true); manualStartMs = now; }
      else    { setPumps(pumpBuang, false); }
      setAck(id, on ? "ok: pompa isi ON" : "ok: pompa isi OFF");
    } else {
      setAck(id, "ditolak: pompa tidak dikenal");
    }

  } else if (strcmp(cmd, "start") == 0) {
    if (mode != MODE_AUTO)                                 setAck(id, "ditolak: mode MANUAL aktif");
    else if (phase != PANTAU)                              setAck(id, "ditolak: siklus sedang berjalan");
    else if (levelPct <= LEVEL_MIN_PCT)                    setAck(id, "ditolak: level air estimasi terlalu rendah");
    else if (siklusJamTerakhir(now) >= MAX_SIKLUS_PER_JAM) setAck(id, "ditolak: batas siklus per jam tercapai");
    else { manualStart = true; setAck(id, "ok: siklus pergantian air dimulai"); }

  } else if (strcmp(cmd, "stop") == 0) {
    setPumps(false, false);
    manualStart = false;
    cycBefore = NAN;                 // siklus terputus: tidak dipakai untuk validasi
    cycPred = NAN;
    if (mode == MODE_AUTO && (phase == BUANG || phase == ISI)) gantiFase(COOLDOWN, now);
    setAck(id, "ok: semua pompa dihentikan");

  } else if (strcmp(cmd, "calibrate") == 0) {
    float lv = doc["level"] | 100.0f;
    levelPct = constrain(lv, 0.0f, 100.0f);
    levelTahan = false;
    simpanModel();
    setAck(id, "ok: level estimasi dikalibrasi");

  } else {
    setAck(id, "ditolak: perintah tidak dikenal");
  }
}

// ===================== MQTT =====================
void setAngka(JsonDocument& doc, const char* key, double v, double skala) {
  if (isnan(v)) doc[key] = nullptr;
  else doc[key] = round(v * skala) / skala;
}

void publishState(uint32_t now) {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["src"] = SUMBER_DATA;
  doc["turbidity"] = round(turbidity * 10) / 10.0;
  doc["raw"] = rawAvg;
  doc["threshold"] = THRESHOLD_PERSEN;
  doc["status"] = (turbidity > THRESHOLD_PERSEN) ? "MELEWATI AMBANG" : "NORMAL";
  doc["phase"] = PHASE_NAME[phase];
  doc["mode"] = (mode == MODE_AUTO) ? "AUTO" : "MANUAL";
  doc["remaining"] = sisaDetik(now);
  doc["phaseTotal"] = durasiFaseMs() / 1000;
  doc["pumpBuang"] = pumpBuang;
  doc["pumpIsi"] = pumpIsi;
  doc["blocked"] = tertahan;
  doc["cycles"] = totalSiklus;
  doc["cyclesLastHour"] = siklusJamTerakhir(now);
  doc["maxCycles"] = MAX_SIKLUS_PER_JAM;
  setAngka(doc, "temp", temperature, 10);
  doc["uptime"] = now / 1000;
  doc["ack"] = lastAck;
  doc["ackMsg"] = lastAckMsg;

  // --- model digital twin ---
  setAngka(doc, "levelEst", levelPct, 10);
  setAngka(doc, "volOut", volOutL, 100);
  setAngka(doc, "volIn", volInL, 100);
  setAngka(doc, "onBuangS", detikBuang, 10);
  setAngka(doc, "onIsiS", detikIsi, 10);
  doc["levelMin"] = LEVEL_MIN_PCT;
  doc["levelLow"] = levelPct <= LEVEL_MIN_PCT;
  doc["levelHold"] = levelTahan;
  float fNom = fraksiSiklusNominal();
  setAngka(doc, "fCycle", fNom * 100.0, 10);
  setAngka(doc, "predNext", prediksiKekeruhan(turbidity, fNom), 10);
  setAngka(doc, "cycPred", cycPred, 10);          // prediksi siklus yang sedang berjalan
  setAngka(doc, "lastBefore", lastBefore, 10);    // validasi siklus terakhir
  setAngka(doc, "lastPred", lastPred, 10);
  setAngka(doc, "lastActual", lastActual, 10);
  doc["cycN"] = cycN;

  char buf[1024];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_STATE, (const uint8_t*)buf, n, false);
}

void jaga_koneksi(uint32_t now) {
  if (WiFi.status() != WL_CONNECTED) return;   // kontrol pompa tetap jalan tanpa jaringan
  if (mqtt.connected()) { mqtt.loop(); return; }
  if (now - tReconnect < 5000) return;
  tReconnect = now;

  String cid = String(DEVICE_ID) + "-" + String((uint16_t)esp_random(), HEX);
  Serial.print("[MQTT] menghubungkan... ");
  if (mqtt.connect(cid.c_str(), nullptr, nullptr, TOPIC_STATUS, 1, true, "offline")) {
    Serial.println("terhubung");
    mqtt.publish(TOPIC_STATUS, "online", true);
    mqtt.subscribe(TOPIC_CMD);
    publishNow = true;
  } else {
    Serial.printf("gagal (rc=%d)\n", mqtt.state());
  }
}

// ===================== LCD =====================
void tampilLcd(uint32_t now) {
  char l1[20], l2[20], out[20];
  if (isnan(temperature)) snprintf(l1, sizeof(l1), "K:%3.0f%% S: --", turbidity);
  else snprintf(l1, sizeof(l1), "K:%3.0f%% S:%4.1fC", turbidity, temperature);

  if (phase == MANUAL) {
    snprintf(l2, sizeof(l2), "MAN B:%s I:%s", pumpBuang ? "ON" : "--", pumpIsi ? "ON" : "--");
  } else if (phase == PANTAU) {
    if (levelTahan) snprintf(l2, sizeof(l2), "LEVEL RENDAH %2.0f%%", levelPct);
    else if (tertahan) snprintf(l2, sizeof(l2), "PANTAU Ditahan");
    else snprintf(l2, sizeof(l2), "PANTAU %s", turbidity > THRESHOLD_PERSEN ? "KERUH!" : "Normal");
  } else {
    snprintf(l2, sizeof(l2), "%s %lus", PHASE_NAME[phase], (unsigned long)sisaDetik(now));
  }
  snprintf(out, sizeof(out), "%-16s", l1);
  lcd.setCursor(0, 0); lcd.print(out);
  snprintf(out, sizeof(out), "%-16s", l2);
  lcd.setCursor(0, 1); lcd.print(out);
}

// ===================== SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_POMPA_BUANG, OUTPUT);
  pinMode(PIN_POMPA_ISI, OUTPUT);
  pinMode(PIN_LED_HIJAU, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_TURBIDITY, INPUT);

  prefs.begin("aquatwin", false);
  muatModel();                      // lanjutkan estimasi level dari sebelum restart
  tModel = millis();
  setPumps(false, false);           // kondisi aman saat menyala
  Serial.printf("[TWIN] level estimasi awal: %.1f%%\n", levelPct);

  tempSensor.begin();
  tempSensor.setWaitForConversion(false);
  tempSensor.requestTemperatures();

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0); lcd.print("AquaTwin v3");
  lcd.setCursor(0, 1); lcd.print("Menyambung WiFi");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS, 6);   // channel 6 = koneksi Wokwi lebih cepat
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqtt);
  mqtt.setBufferSize(1024);

  for (uint8_t i = 0; i < JUMLAH_SAMPEL; i++) bacaKekeruhan();
  phaseStart = millis();
}

void loop() {
  uint32_t now = millis();

  if (now - tSampel >= 200)  { tSampel = now; bacaKekeruhan(); }
  if (now - tTemp   >= 2000) { tTemp   = now; bacaSuhu(); }

  jalankanMesinStatus(now);
  jaga_koneksi(now);

  if (publishNow || now - tPublish >= 2000) {
    publishNow = false;
    tPublish = now;
    publishState(now);
  }
  if (now - tLcd >= 500) { tLcd = now; tampilLcd(now); }
}
