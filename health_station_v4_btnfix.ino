/*
 ============================================================
  HEALTH STATION v4 — ESP32-S3  (Full IoT + Settings)
 ============================================================
  Hardware
  ─────────────────────────────────────────────────────────
  ILI9341 TFT   MOSI=11 MISO=13 CLK=12 CS=10 DC=9  RST=8
  HC-SR04       TRIG=4  ECHO=5
  Scale UART    Serial1  RX=18 TX=17  9600
  Printer UART  Serial2  TX=16 RX=15  (baud from settings)
  INMP441 I2S   SCK=41  WS=42  SD=2   L/R→GND
  BTN Listen    GPIO6    BTN Print GPIO7   BTN Clear GPIO21

  New in v4
  ─────────────────────────────────────────────────────────
  • LittleFS  — /settings.json persists across reboots
  • ESPAsyncWebServer + AsyncTCP
  • Full IoT dashboard (live SSE, stats, measure, print)
  • Settings page — change API key, WiFi, language, baud,
    sensor height, record duration — no reflash needed
  • REST API — /api/status /api/measure /api/print
               /api/clear  /api/settings /api/reboot
  • All v3 bug fixes retained
    (WDT removed, raw-PCM STT, printer byte debug)

  Extra libraries (install via .zip in Arduino)
  ─────────────────────────────────────────────────────────
  ESPAsyncWebServer  github.com/me-no-dev/ESPAsyncWebServer
  AsyncTCP           github.com/me-no-dev/AsyncTCP
  LittleFS           built-in with ESP32 board pkg v2+

  Partition: Tools → Partition Scheme →
             "Default 4MB with spiffs"
 ============================================================
*/

// ── Includes ──────────────────────────────────────────────
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <driver/i2s.h>
#include <HardwareSerial.h>
#include <LittleFS.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <math.h>
#include <time.h>

// ── Settings defaults ─────────────────────────────────────
#define DEF_WIFI_SSID      "SWM"
#define DEF_WIFI_PASS      "12345678"
#define DEF_API_KEY        "YOUR_GOOGLE_STT_API_KEY"
#define DEF_LANGUAGE       "en-IN"
#define DEF_SENSOR_H       200
#define DEF_RECORD_SEC     4
#define DEF_PRINTER_BAUD   9600
#define DEF_NTP_OFFSET     19800   // IST = UTC+5:30
#define SETTINGS_FILE      "/settings.json"

// ── Runtime settings struct ───────────────────────────────
struct Cfg {
  String wifiSSID, wifiPass, apiKey, language;
  int    sensorH, recordSec, printerBaud, ntpOffset;
};
Cfg cfg;

// ── TFT pins ──────────────────────────────────────────────
#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8
#define TFT_MOSI 11
#define TFT_MISO 13
#define TFT_CLK  12

// ── HC-SR04 ───────────────────────────────────────────────
#define TRIG_PIN      4
#define ECHO_PIN      5
#define MAX_H_CM    220
#define MIN_H_CM     50
#define SOUND_US   0.01715f

// ── Buttons ───────────────────────────────────────────────
#define BTN_LISTEN  6
#define BTN_PRINT   7
#define BTN_CLEAR  21

// ── I2S INMP441 ───────────────────────────────────────────
#define I2S_SCK  41
#define I2S_WS   42
#define I2S_SD    2
#define I2S_PORT I2S_NUM_0
#define SAMPLE_RATE       16000
#define I2S_DMA_BUF_COUNT  4
#define I2S_DMA_BUF_LEN   512
// Buffer holds max 8s; actual recording uses cfg.recordSec
#define MAX_REC_SEC  8
#define AUDIO_SAMPLES (SAMPLE_RATE * MAX_REC_SEC)

// ── UARTs ─────────────────────────────────────────────────
HardwareSerial ScaleSerial(1);
HardwareSerial PrinterSerial(2);

// ── TFT colors ────────────────────────────────────────────
#define C_BG     0x0841
#define C_PANEL  0x1082
#define C_CYAN   0x07FF
#define C_ACCENT 0x07FF
#define C_GREEN  0x07E0
#define C_YELLOW 0xFFE0
#define C_RED    0xF800
#define C_WHITE  0xFFFF
#define C_LTGRAY 0xC618
#define C_DKGRAY 0x4208
#define C_ORANGE 0xFC60

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_MOSI, TFT_CLK, TFT_RST, TFT_MISO);

// ── Web server + SSE ──────────────────────────────────────
AsyncWebServer   server(80);
AsyncEventSource events("/events");

// ── Patient state ─────────────────────────────────────────
struct Patient {
  String name, bmiCat, timestamp;
  float  heightCm = 0, weightKg = 0, bmi = 0;
  bool   ready = false;
};
Patient pat;

// ── Globals ───────────────────────────────────────────────
int16_t* audioBuf     = nullptr;
bool     wifiOK       = false;
volatile bool webMeasure = false;
volatile bool webPrint   = false;
String   webName;

// ── Printer byte counter ──────────────────────────────────
static uint32_t prTxBytes = 0;

// ════════════════════════════════════════════════════════════
//  SETTINGS — LittleFS
// ════════════════════════════════════════════════════════════
void cfgDefaults() {
  cfg.wifiSSID    = DEF_WIFI_SSID;
  cfg.wifiPass    = DEF_WIFI_PASS;
  cfg.apiKey      = DEF_API_KEY;
  cfg.language    = DEF_LANGUAGE;
  cfg.sensorH     = DEF_SENSOR_H;
  cfg.recordSec   = DEF_RECORD_SEC;
  cfg.printerBaud = DEF_PRINTER_BAUD;
  cfg.ntpOffset   = DEF_NTP_OFFSET;
}

void loadCfg() {
  cfgDefaults();
  if (!LittleFS.exists(SETTINGS_FILE)) {
    Serial.println("[CFG]  No settings.json — using defaults"); return;
  }
  File f = LittleFS.open(SETTINGS_FILE, "r");
  DynamicJsonDocument d(1024);
  if (deserializeJson(d, f) == DeserializationError::Ok) {
    cfg.wifiSSID    = d["wifiSSID"]    | DEF_WIFI_SSID;
    cfg.wifiPass    = d["wifiPass"]    | DEF_WIFI_PASS;
    cfg.apiKey      = d["apiKey"]      | DEF_API_KEY;
    cfg.language    = d["language"]    | DEF_LANGUAGE;
    cfg.sensorH     = d["sensorH"]     | DEF_SENSOR_H;
    cfg.recordSec   = d["recordSec"]   | DEF_RECORD_SEC;
    cfg.printerBaud = d["printerBaud"] | DEF_PRINTER_BAUD;
    cfg.ntpOffset   = d["ntpOffset"]   | DEF_NTP_OFFSET;
    Serial.println("[CFG]  Settings loaded from flash");
  } else {
    Serial.println("[CFG]  Parse error — using defaults");
  }
  f.close();
}

void saveCfg() {
  DynamicJsonDocument d(1024);
  d["wifiSSID"]    = cfg.wifiSSID;
  d["wifiPass"]    = cfg.wifiPass;
  d["apiKey"]      = cfg.apiKey;
  d["language"]    = cfg.language;
  d["sensorH"]     = cfg.sensorH;
  d["recordSec"]   = cfg.recordSec;
  d["printerBaud"] = cfg.printerBaud;
  d["ntpOffset"]   = cfg.ntpOffset;
  File f = LittleFS.open(SETTINGS_FILE, "w");
  serializeJson(d, f);
  f.close();
  Serial.println("[CFG]  Settings saved");
}

// ── Forward declarations ───────────────────────────────────
void doMeasure(bool fromWeb=false, String nameOverride="");
void doPrint();
void clearPat();
void drawIdleScreen();
void drawListeningScreen();
void drawResultScreen();
void showStatus(String msg, uint16_t col);
void showError(String msg);
void sendSSE(const char* ev, String data);
void printerSelfTest();
void apiTest();
void i2sInit();
bool micTest();
String recordName();
String sendSTT(uint8_t* pcm, size_t len);
float measureHeight();
float readWeight();
void setupServer();
bool btnPressed(uint8_t pin);

// ════════════════════════════════════════════════════════════
//  SETUP
// ════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(600);
  Serial.println("\n========================================");
  Serial.println("  HEALTH STATION v4 — IoT Build");
  Serial.println("========================================");
  Serial.printf("[MEM]  Free heap at boot: %u bytes\n", ESP.getFreeHeap());
  Serial.printf("[MEM]  PSRAM size: %u bytes\n", ESP.getPsramSize());
  Serial.printf("[MEM]  Free PSRAM: %u bytes\n", ESP.getFreePsram());

  pinMode(BTN_LISTEN, INPUT_PULLUP);
  pinMode(BTN_PRINT,  INPUT_PULLUP);
  pinMode(BTN_CLEAR,  INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Let pull-ups settle before reading — GPIO floating during
  // power-on can look like a pressed button for a few ms
  delay(200);

  // Print raw pin states so we can see if any are stuck LOW
  Serial.printf("[BTN]  Boot pin state: LISTEN(GPIO%d)=%d  PRINT(GPIO%d)=%d  CLEAR(GPIO%d)=%d\n",
    BTN_LISTEN, digitalRead(BTN_LISTEN),
    BTN_PRINT,  digitalRead(BTN_PRINT),
    BTN_CLEAR,  digitalRead(BTN_CLEAR));
  Serial.println("[BTN]  All should read 1 (HIGH). If any reads 0 = floating or stuck.");
  if (digitalRead(BTN_LISTEN) == LOW)
    Serial.printf("[BTN]  WARNING: BTN_LISTEN GPIO%d is LOW at boot — check wiring!\n", BTN_LISTEN);
  if (digitalRead(BTN_PRINT) == LOW)
    Serial.printf("[BTN]  WARNING: BTN_PRINT  GPIO%d is LOW at boot — check wiring!\n", BTN_PRINT);
  if (digitalRead(BTN_CLEAR) == LOW)
    Serial.printf("[BTN]  WARNING: BTN_CLEAR  GPIO%d is LOW at boot — check wiring!\n", BTN_CLEAR);

  tft.begin(); tft.setRotation(1);
  drawSplash();

  // LittleFS
  if (!LittleFS.begin(true)) { LittleFS.format(); LittleFS.begin(); }
  Serial.printf("[FS]   %uKB used / %uKB total\n",
    LittleFS.usedBytes()/1024, LittleFS.totalBytes()/1024);

  loadCfg();
  Serial.printf("[CFG]  SSID=%s  sensorH=%dcm  rec=%ds  prBaud=%d\n",
    cfg.wifiSSID.c_str(), cfg.sensorH, cfg.recordSec, cfg.printerBaud);

  ScaleSerial.begin(9600, SERIAL_8N1, 18, 17);
  PrinterSerial.begin(cfg.printerBaud, SERIAL_8N1, 15, 16);

  // ── Audio buffer — PSRAM first, internal RAM fallback ────
  // CRITICAL ORDER: allocate audio buffer BEFORE WiFi so we
  // know how much RAM is available. BUT use PSRAM (ps_malloc)
  // so the 256KB block comes from external PSRAM, not the
  // 320KB internal RAM that WiFi needs (~60-80KB minimum).
  size_t bufB = AUDIO_SAMPLES * sizeof(int16_t);
  Serial.printf("[MEM]  Allocating audio buf: %u bytes...\n", (unsigned)bufB);

  if (ESP.getPsramSize() > 0) {
    // PSRAM available — use it, keeps internal RAM free for WiFi
    audioBuf = (int16_t*)ps_malloc(bufB);
    Serial.printf("[MEM]  Using PSRAM. Free PSRAM after: %u bytes\n", ESP.getFreePsram());
  } else {
    // No PSRAM — reduce buffer to 4s max to leave room for WiFi
    Serial.println("[MEM]  No PSRAM detected — reducing audio buf to 4s max");
    bufB = (size_t)(SAMPLE_RATE * 4) * sizeof(int16_t);  // hard cap at 4s
    audioBuf = (int16_t*)malloc(bufB);
  }

  if (!audioBuf) {
    Serial.printf("[MEM]  FATAL: audio malloc failed. Free heap: %u\n", ESP.getFreeHeap());
    showError("malloc fail! No PSRAM?");
    while(1) delay(1000);
  }
  memset(audioBuf, 0, bufB);
  Serial.printf("[MEM]  Audio buf OK. Free heap: %u  Free PSRAM: %u\n",
    ESP.getFreeHeap(), ESP.getFreePsram());

  // ── WiFi ──────────────────────────────────────────────────
  Serial.println("[WIFI] Starting (STA mode)...");
  showStatus("Connecting WiFi...", C_YELLOW);
  WiFi.disconnect(true);
  delay(200);
  WiFi.mode(WIFI_STA);
  delay(200);
  Serial.printf("[WIFI] Heap before begin: %u\n", ESP.getFreeHeap());
  WiFi.begin(cfg.wifiSSID.c_str(), cfg.wifiPass.c_str());

  Serial.printf("[WIFI] Connecting to \"%s\"", cfg.wifiSSID.c_str());
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 60) {
    delay(500); Serial.print("."); tries++;
    if (tries % 10 == 0)
      Serial.printf("\n[WIFI] status=%d  heap=%u", WiFi.status(), ESP.getFreeHeap());
  }
  Serial.println();
  wifiOK = (WiFi.status() == WL_CONNECTED);

  if (wifiOK) {
    Serial.printf("[WIFI] Connected! IP=%s  RSSI=%ddBm  heap=%u\n",
      WiFi.localIP().toString().c_str(), WiFi.RSSI(), ESP.getFreeHeap());
    configTime(cfg.ntpOffset, 0, "pool.ntp.org");
    setupServer();
    server.begin();
    Serial.printf("[WEB]  http://%s\n",        WiFi.localIP().toString().c_str());
    Serial.printf("[WEB]  http://%s/settings\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.printf("[WIFI] FAILED — status=%d\n", WiFi.status());
    Serial.println("[WIFI] 1=NO_SSID  3=WRONG_PASS  6=DISCONNECTED  254=NO_SHIELD(low RAM)");
    Serial.printf("[WIFI] Heap now: %u — need ~60KB free for WiFi stack\n", ESP.getFreeHeap());
    if (ESP.getFreeHeap() < 60000)
      Serial.println("[WIFI] DIAGNOSIS: not enough free heap. Enable PSRAM in board settings.");
  }

  // ── I2S ───────────────────────────────────────────────────
  i2sInit();
  showStatus("Testing mic...", C_CYAN);
  bool micOK = micTest();
  showStatus(micOK ? "Mic OK!" : "Mic FAIL - check wiring!", micOK ? C_GREEN : C_RED);
  delay(1500);

  if (digitalRead(BTN_PRINT) == LOW) printerSelfTest();
  if (digitalRead(BTN_CLEAR) == LOW) apiTest();

  clearPat();
  Serial.println("========================================");
  if (wifiOK)
    Serial.printf("  READY  http://%s\n", WiFi.localIP().toString().c_str());
  else
    Serial.println("  READY (no WiFi — physical buttons only)");
  Serial.println("  BTN1=Measure  BTN2=Print  BTN3=Clear");
  Serial.println("========================================\n");
  drawIdleScreen();
}

// ════════════════════════════════════════════════════════════
//  BUTTON — debounce helper
//  Returns true only if the pin has been continuously LOW
//  for at least HOLD_MS milliseconds. This filters out:
//    • floating GPIO noise (random spikes, microseconds long)
//    • boot-state glitches (pin briefly LOW during power-on)
//    • RF interference from WiFi/I2S initialisation
// ════════════════════════════════════════════════════════════
#define BTN_HOLD_MS  50   // must be held LOW this long to count

bool btnPressed(uint8_t pin) {
  if (digitalRead(pin) != LOW) return false;      // fast reject
  delay(BTN_HOLD_MS);                             // wait hold time
  return (digitalRead(pin) == LOW);               // confirm still LOW
}

// ════════════════════════════════════════════════════════════
//  LOOP
// ════════════════════════════════════════════════════════════
void loop() {
  // Web-triggered actions
  if (webMeasure) {
    webMeasure = false;
    Serial.println("[WEB]  Measure triggered");
    doMeasure(true, webName);
    return;
  }
  if (webPrint) {
    webPrint = false;
    if (pat.ready) doPrint();
    else sendSSE("error_msg", "No data to print");
    return;
  }

  // Physical buttons — 300ms between actions, 50ms hold to confirm
  static unsigned long lastAction = 0;
  if (millis() - lastAction < 300) return;

  if (btnPressed(BTN_LISTEN)) {
    lastAction = millis();
    Serial.printf("[BTN]  BTN1 Measure (GPIO%d confirmed LOW)\n", BTN_LISTEN);
    doMeasure();
  }
  else if (btnPressed(BTN_PRINT)) {
    lastAction = millis();
    Serial.printf("[BTN]  BTN2 Print (GPIO%d confirmed LOW)\n", BTN_PRINT);
    if (pat.ready) doPrint();
    else { showStatus("No data!", C_ORANGE); delay(1200); drawIdleScreen(); }
  }
  else if (btnPressed(BTN_CLEAR)) {
    lastAction = millis();
    Serial.printf("[BTN]  BTN3 Clear (GPIO%d confirmed LOW)\n", BTN_CLEAR);
    clearPat(); drawIdleScreen();
  }
}

// ════════════════════════════════════════════════════════════
//  SSE
// ════════════════════════════════════════════════════════════
void sendSSE(const char* ev, String data) {
  if (wifiOK) events.send(data.c_str(), ev, millis());
  Serial.printf("[SSE]  %s: %s\n", ev, data.c_str());
}

// ════════════════════════════════════════════════════════════
//  WEB SERVER ROUTES
// ════════════════════════════════════════════════════════════
void setupServer() {
  events.onConnect([](AsyncEventSourceClient* c){
    c->send("connected","status",millis());
  });
  server.addHandler(&events);

  // Pages
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* r){
    r->send(200,"text/html", dashHTML());
  });
  server.on("/settings", HTTP_GET, [](AsyncWebServerRequest* r){
    r->send(200,"text/html", settingsHTML());
  });

  // ── /api/status ────────────────────────────────────────
  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* r){
    DynamicJsonDocument d(512);
    d["ready"]     = pat.ready;
    d["name"]      = pat.name;
    d["heightCm"]  = pat.heightCm;
    d["weightKg"]  = pat.weightKg;
    d["bmi"]       = pat.bmi;
    d["bmiCat"]    = pat.bmiCat;
    d["ts"]        = pat.timestamp;
    d["ip"]        = WiFi.localIP().toString();
    d["rssi"]      = WiFi.RSSI();
    d["heap"]      = ESP.getFreeHeap();
    d["uptime"]    = millis()/1000;
    d["flashUsed"] = LittleFS.usedBytes();
    d["flashTotal"]= LittleFS.totalBytes();
    String o; serializeJson(d,o);
    r->send(200,"application/json",o);
  });

  // ── /api/measure ───────────────────────────────────────
  server.on("/api/measure", HTTP_POST,
    [](AsyncWebServerRequest* r){},
    nullptr,
    [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t, size_t){
      String name = "";
      if (len > 0) {
        DynamicJsonDocument d(256);
        if (deserializeJson(d,reinterpret_cast<char*>(data)) == DeserializationError::Ok)
          name = d["name"] | "";
      }
      webName    = name;
      webMeasure = true;
      r->send(200,"application/json","{\"status\":\"measuring\"}");
    });

  // ── /api/print ─────────────────────────────────────────
  server.on("/api/print", HTTP_POST, [](AsyncWebServerRequest* r){
    webPrint = true;
    r->send(200,"application/json","{\"status\":\"printing\"}");
  });

  // ── /api/clear ─────────────────────────────────────────
  server.on("/api/clear", HTTP_POST, [](AsyncWebServerRequest* r){
    clearPat();
    r->send(200,"application/json","{\"status\":\"cleared\"}");
  });

  // ── /api/settings GET ──────────────────────────────────
  server.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest* r){
    DynamicJsonDocument d(1024);
    d["wifiSSID"]    = cfg.wifiSSID;
    d["wifiPass"]    = "••••••••";   // never expose
    d["apiKey"]      = cfg.apiKey;
    d["language"]    = cfg.language;
    d["sensorH"]     = cfg.sensorH;
    d["recordSec"]   = cfg.recordSec;
    d["printerBaud"] = cfg.printerBaud;
    d["ntpOffset"]   = cfg.ntpOffset;
    String o; serializeJson(d,o);
    r->send(200,"application/json",o);
  });

  // ── /api/settings POST ─────────────────────────────────
  server.on("/api/settings", HTTP_POST,
    [](AsyncWebServerRequest* r){},
    nullptr,
    [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t, size_t){
      DynamicJsonDocument d(1024);
      if (deserializeJson(d,reinterpret_cast<char*>(data)) != DeserializationError::Ok){
        r->send(400,"application/json","{\"error\":\"bad JSON\"}"); return;
      }
      if (d.containsKey("wifiSSID"))  cfg.wifiSSID    = d["wifiSSID"].as<String>();
      if (d.containsKey("wifiPass") && String(d["wifiPass"].as<const char*>()) != "••••••••")
                                      cfg.wifiPass    = d["wifiPass"].as<String>();
      if (d.containsKey("apiKey"))    cfg.apiKey      = d["apiKey"].as<String>();
      if (d.containsKey("language"))  cfg.language    = d["language"].as<String>();
      if (d.containsKey("sensorH"))   cfg.sensorH     = d["sensorH"];
      if (d.containsKey("recordSec")) cfg.recordSec   = d["recordSec"];
      if (d.containsKey("printerBaud")) cfg.printerBaud = d["printerBaud"];
      if (d.containsKey("ntpOffset")) cfg.ntpOffset   = d["ntpOffset"];
      saveCfg();
      r->send(200,"application/json",
        "{\"status\":\"saved\",\"note\":\"Reboot for WiFi/baud changes\"}");
    });

  // ── /api/reboot ────────────────────────────────────────
  server.on("/api/reboot", HTTP_POST, [](AsyncWebServerRequest* r){
    r->send(200,"application/json","{\"status\":\"rebooting\"}");
    delay(400); ESP.restart();
  });

  server.onNotFound([](AsyncWebServerRequest* r){
    r->send(404,"text/plain","Not found");
  });
}

// ════════════════════════════════════════════════════════════
//  DASHBOARD HTML
// ════════════════════════════════════════════════════════════
String dashHTML() {
  return R"RAW(<!DOCTYPE html><html lang="en"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Health Station</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
:root{
  --bg:#070d15;--s:#0c1520;--c:#111c2c;--b:#1a2a40;
  --cy:#00e5ff;--gr:#00e676;--ye:#ffd740;--re:#ff4444;--or:#ff9100;
  --tx:#d8e8f8;--mu:#445566;--wh:#ffffff;
  --f:'Segoe UI',system-ui,sans-serif
}
body{background:var(--bg);color:var(--tx);font-family:var(--f);min-height:100vh}
a{text-decoration:none}

/* Header */
header{display:flex;align-items:center;justify-content:space-between;
  padding:12px 22px;background:var(--s);border-bottom:1px solid var(--b);
  position:sticky;top:0;z-index:100;gap:12px}
.logo{display:flex;align-items:center;gap:10px;flex-shrink:0}
.logo-ico{width:34px;height:34px;background:linear-gradient(135deg,var(--cy),#005fa3);
  border-radius:9px;display:flex;align-items:center;justify-content:center;font-size:18px}
.logo h1{font-size:15px;font-weight:700;color:var(--wh);letter-spacing:.3px}
.logo p{font-size:10px;color:var(--mu);margin-top:1px}
.hright{display:flex;align-items:center;gap:10px}
.badge{padding:3px 10px;border-radius:20px;font-size:11px;font-weight:700;letter-spacing:.5px}
.bon{background:#002b1a;color:var(--gr);border:1px solid #004d2e}
.boff{background:#2b0000;color:var(--re);border:1px solid #4d0000}
nav a{padding:5px 13px;border:1px solid var(--b);color:var(--tx);border-radius:8px;
  font-size:12px;transition:.15s}
nav a:hover{border-color:var(--cy);color:var(--cy)}
nav{display:flex;gap:6px}

/* Layout */
main{max-width:1040px;margin:0 auto;padding:20px;display:flex;flex-direction:column;gap:16px}

/* Cards */
.card{background:var(--c);border:1px solid var(--b);border-radius:14px;padding:20px}
.ct{font-size:10px;font-weight:700;letter-spacing:1.6px;text-transform:uppercase;
  color:var(--mu);margin-bottom:14px}

/* Status bar */
#sb{background:var(--s);border:1px solid var(--b);border-radius:10px;
  padding:10px 16px;display:flex;align-items:center;gap:10px;font-size:13px}
.dot{width:8px;height:8px;border-radius:50%;flex-shrink:0;transition:background .3s}
.idle{background:var(--mu)}.active{background:var(--cy);animation:pu 1.4s infinite}
.done{background:var(--gr)}.err{background:var(--re)}
@keyframes pu{0%,100%{opacity:1}50%{opacity:.25}}

/* Metric grid */
.mg{display:grid;grid-template-columns:repeat(auto-fit,minmax(135px,1fr));gap:11px}
.metric{background:var(--s);border:1px solid var(--b);border-radius:10px;
  padding:14px;position:relative;overflow:hidden}
.metric::before{content:'';position:absolute;top:0;left:0;right:0;height:2px}
.cy::before{background:var(--cy)}.gr::before{background:var(--gr)}
.ye::before{background:var(--ye)}.or::before{background:var(--or)}.re::before{background:var(--re)}
.ml{font-size:10px;font-weight:700;letter-spacing:1.2px;text-transform:uppercase;
  color:var(--mu);margin-bottom:7px}
.mv{font-size:26px;font-weight:700;color:var(--wh);line-height:1}
.mun{font-size:12px;color:var(--mu);margin-left:2px}
.mc{font-size:11px;color:var(--mu);margin-top:5px}

/* Action area */
.ar{display:flex;gap:10px;flex-wrap:wrap}
input.inp{flex:1;min-width:180px;background:var(--s);border:1px solid var(--b);
  color:var(--tx);border-radius:9px;padding:9px 14px;font-size:13px;outline:none;
  font-family:var(--f)}
input.inp:focus{border-color:var(--cy)}
input.inp::placeholder{color:var(--mu)}
.btn{display:flex;align-items:center;gap:7px;padding:9px 18px;border:none;
  border-radius:9px;font-size:13px;font-weight:600;cursor:pointer;
  transition:all .15s;white-space:nowrap}
.btn:disabled{opacity:.4;cursor:not-allowed}
.bc{background:var(--cy);color:#000}.bc:hover:not(:disabled){filter:brightness(1.15)}
.bg{background:var(--gr);color:#000}.bg:hover:not(:disabled){filter:brightness(1.15)}
.bout{background:transparent;color:var(--tx);border:1px solid var(--b)}
.bout:hover:not(:disabled){border-color:var(--cy);color:var(--cy)}
.br{background:var(--re);color:#fff}.br:hover:not(:disabled){filter:brightness(1.2)}

/* Device stats */
.sr{display:flex;gap:20px;flex-wrap:wrap}
.si .lb{font-size:10px;letter-spacing:1px;text-transform:uppercase;color:var(--mu);margin-bottom:2px}
.si .vl{font-size:13px;font-weight:600}

/* Progress overlay */
#ov{display:none;position:fixed;inset:0;background:rgba(7,13,21,.9);
  z-index:300;align-items:center;justify-content:center}
#ov.show{display:flex}
.oc{background:var(--c);border:1px solid var(--b);border-radius:16px;
  padding:28px 36px;min-width:290px;text-align:center}
.oh{font-size:15px;font-weight:700;color:var(--wh);margin-bottom:5px}
.os{font-size:12px;color:var(--mu);margin-bottom:18px}
.pb{background:var(--s);border-radius:4px;height:4px;overflow:hidden;margin-bottom:16px}
.pbf{height:100%;background:var(--cy);border-radius:4px;width:0%;transition:width .4s ease}
.steps{text-align:left;display:flex;flex-direction:column;gap:7px}
.step{display:flex;align-items:center;gap:8px;font-size:12px;color:var(--mu)}
.step.a{color:var(--cy)}.step.d{color:var(--gr)}
.si2{width:15px;text-align:center;flex-shrink:0;font-size:13px}

@media(max-width:560px){
  header{padding:10px 14px}
  .ar{flex-direction:column}
  .btn{justify-content:center}
  .mv{font-size:20px}
}
</style></head><body>
<header>
  <div class="logo">
    <div class="logo-ico">&#x2665;</div>
    <div><h1>Health Station</h1><p>ESP32-S3 &bull; IoT v4</p></div>
  </div>
  <div class="hright">
    <span id="wbadge" class="badge bon">&#x25CF; ONLINE</span>
    <span id="hdrip" style="font-size:11px;color:var(--mu)"></span>
    <nav>
      <a href="/">&#x1F3E0; Dashboard</a>
      <a href="/settings">&#x2699;&#xFE0F; Settings</a>
    </nav>
  </div>
</header>

<!-- Progress overlay -->
<div id="ov">
  <div class="oc">
    <div class="oh">Measuring...</div>
    <div class="os" id="ov-s">Please stand still</div>
    <div class="pb"><div class="pbf" id="pbf"></div></div>
    <div class="steps">
      <div class="step" id="st0"><span class="si2">○</span>Listening for name</div>
      <div class="step" id="st1"><span class="si2">○</span>Measuring height</div>
      <div class="step" id="st2"><span class="si2">○</span>Reading weight</div>
      <div class="step" id="st3"><span class="si2">○</span>Calculating BMI</div>
    </div>
  </div>
</div>

<main>

<!-- Status bar -->
<div id="sb">
  <div class="dot idle" id="dot"></div>
  <span id="stxt">Ready — type a name and press Measure, or use physical button</span>
</div>

<!-- Live metrics -->
<div class="card">
  <div class="ct">Current Measurement</div>
  <div class="mg">
    <div class="metric cy">
      <div class="ml">Patient</div>
      <div class="mv" id="mn" style="font-size:17px;margin-top:3px">&mdash;</div>
    </div>
    <div class="metric cy">
      <div class="ml">Height</div>
      <div class="mv" id="mh">&mdash;<span class="mun">cm</span></div>
    </div>
    <div class="metric gr">
      <div class="ml">Weight</div>
      <div class="mv" id="mw">&mdash;<span class="mun">kg</span></div>
    </div>
    <div class="metric ye" id="mbmic">
      <div class="ml">BMI</div>
      <div class="mv" id="mb">&mdash;</div>
      <div class="mc" id="mbc"></div>
    </div>
  </div>
  <div style="margin-top:12px;font-size:11px;color:var(--mu)">
    Recorded: <span id="mts">&mdash;</span>
  </div>
</div>

<!-- Actions -->
<div class="card">
  <div class="ct">Actions</div>
  <div class="ar" style="margin-bottom:11px">
    <input class="inp" id="nameinp" type="text"
      placeholder="Patient name (blank = voice capture)" maxlength="40">
  </div>
  <div class="ar">
    <button class="btn bc" onclick="doMeasure()">&#x25B6; Measure</button>
    <button class="btn bg" onclick="doPrint()">&#x1F5A8; Print Receipt</button>
    <button class="btn bout" onclick="doClear()">&#x2715; Clear</button>
    <button class="btn br" style="margin-left:auto"
      onclick="confirm('Reboot ESP32?')&&doReboot()">&#x21BA; Reboot</button>
  </div>
</div>

<!-- Device stats -->
<div class="card">
  <div class="ct">Device Stats</div>
  <div class="sr">
    <div class="si"><div class="lb">IP Address</div><div class="vl" id="dip">&mdash;</div></div>
    <div class="si"><div class="lb">WiFi RSSI</div><div class="vl" id="drssi">&mdash;</div></div>
    <div class="si"><div class="lb">Free Heap</div><div class="vl" id="dheap">&mdash;</div></div>
    <div class="si"><div class="lb">Flash</div><div class="vl" id="dflash">&mdash;</div></div>
    <div class="si"><div class="lb">Uptime</div><div class="vl" id="dup">&mdash;</div></div>
  </div>
</div>

</main>
<script>
// ── Helpers ──────────────────────────────────────────────
const $=id=>document.getElementById(id);
function setSt(msg,type='idle'){
  $('stxt').textContent=msg;
  $('dot').className='dot '+type;
}
function bmiClass(b){
  if(!b||b<=0)return'ye';
  if(b<18.5)return'ye';if(b<25)return'gr';if(b<30)return'or';return're';
}
function updateCard(d){
  $('mn').textContent=d.name||'—';
  $('mh').innerHTML=d.heightCm>0?d.heightCm.toFixed(1)+'<span class="mun">cm</span>':'—';
  $('mw').innerHTML=d.weightKg>0?d.weightKg.toFixed(2)+'<span class="mun">kg</span>':'—';
  $('mb').textContent=d.bmi>0?d.bmi.toFixed(1):'—';
  $('mbc').textContent=d.bmiCat||'';
  $('mts').textContent=d.ts||'—';
  $('mbmic').className='metric '+bmiClass(d.bmi);
}
function updateStats(d){
  $('dip').textContent=d.ip||'—';
  $('drssi').textContent=(d.rssi||'—')+' dBm';
  $('dheap').textContent=d.heap?((d.heap/1024).toFixed(0)+' KB'):'—';
  $('dflash').textContent=d.flashUsed?
    (d.flashUsed/1024).toFixed(0)+'/'+(d.flashTotal/1024).toFixed(0)+' KB':'—';
  const u=d.uptime||0;
  $('dup').textContent=Math.floor(u/3600)+'h '+Math.floor((u%3600)/60)+'m '+(u%60)+'s';
  $('hdrip').textContent=d.ip||'';
}

// ── Overlay ──────────────────────────────────────────────
function showOv(show){
  $('ov').className=show?'show':'';
  if(show){
    ['st0','st1','st2','st3'].forEach(id=>{
      $(id).className='step';$(id).querySelector('.si2').textContent='○';
    });
    $('pbf').style.width='0%';
    $('ov-s').textContent='Please stand still';
  }
}
function stepA(i,msg){
  $('st'+i).className='step a';
  $('st'+i).querySelector('.si2').textContent='▶';
  $('ov-s').textContent=msg;
}
function stepD(i,pct){
  $('st'+i).className='step d';
  $('st'+i).querySelector('.si2').textContent='✓';
  $('pbf').style.width=pct+'%';
}

// ── Actions ──────────────────────────────────────────────
let busy=false;
async function doMeasure(){
  if(busy)return; busy=true;
  const name=$('nameinp').value.trim();
  setSt('Sending measure command...','active');
  showOv(true);
  try{
    await fetch('/api/measure',{method:'POST',
      headers:{'Content-Type':'application/json'},
      body:JSON.stringify({name})});
  }catch(e){setSt('Connection error','err');showOv(false);busy=false;}
}
async function doPrint(){
  setSt('Sending print...','active');
  await fetch('/api/print',{method:'POST'});
  setSt('Print sent','done');
  setTimeout(()=>setSt('Ready','idle'),3000);
}
async function doClear(){
  await fetch('/api/clear',{method:'POST'});
  updateCard({});setSt('Cleared','done');
  setTimeout(()=>setSt('Ready','idle'),2000);
}
async function doReboot(){
  setSt('Rebooting...','active');
  await fetch('/api/reboot',{method:'POST'});
}

// ── SSE ──────────────────────────────────────────────────
const es=new EventSource('/events');
es.addEventListener('step',e=>{
  const d=JSON.parse(e.data);
  const idx={voice:0,height:1,weight:2,bmi:3}[d.id];
  const msgs={voice:'Listening for name...',height:'Measuring height...',
              weight:'Reading weight scale...',bmi:'Calculating BMI...'};
  const pcts={voice:20,height:50,weight:80,bmi:100};
  if(d.state==='start') stepA(idx,msgs[d.id]);
  else stepD(idx,pcts[d.id]);
});
es.addEventListener('result',e=>{
  const d=JSON.parse(e.data);
  updateCard(d); showOv(false); busy=false;
  setSt('Done — '+(d.name||'Patient')+' | BMI '+(d.bmi?d.bmi.toFixed(1):'—'),'done');
  setTimeout(()=>setSt('Ready','idle'),8000);
});
es.addEventListener('error_msg',e=>{
  setSt('Error: '+e.data,'err');showOv(false);busy=false;
});
es.onerror=()=>{$('wbadge').className='badge boff';$('wbadge').textContent='● OFFLINE';};
es.onopen=()=>{$('wbadge').className='badge bon';$('wbadge').textContent='● ONLINE';};

// ── Poll status ──────────────────────────────────────────
async function poll(){
  try{
    const r=await fetch('/api/status');
    const d=await r.json();
    if(d.ready) updateCard(d);
    updateStats(d);
  }catch(e){}
}
poll(); setInterval(poll,12000);
</script></body></html>)RAW";
}

// ════════════════════════════════════════════════════════════
//  SETTINGS PAGE HTML
// ════════════════════════════════════════════════════════════
String settingsHTML() {
  // Build selected strings for dropdowns
  String selEnIN = cfg.language=="en-IN"?"selected":"";
  String selEnUS = cfg.language=="en-US"?"selected":"";
  String selEnGB = cfg.language=="en-GB"?"selected":"";
  String selTaIN = cfg.language=="ta-IN"?"selected":"";
  String selHiIN = cfg.language=="hi-IN"?"selected":"";
  String sel9600  = cfg.printerBaud==9600?"selected":"";
  String sel19200 = cfg.printerBaud==19200?"selected":"";
  String sel38400 = cfg.printerBaud==38400?"selected":"";
  String sel115k  = cfg.printerBaud==115200?"selected":"";

  String h = R"RAW(<!DOCTYPE html><html lang="en"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Settings — Health Station</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
:root{
  --bg:#070d15;--s:#0c1520;--c:#111c2c;--b:#1a2a40;
  --cy:#00e5ff;--gr:#00e676;--ye:#ffd740;--re:#ff4444;
  --tx:#d8e8f8;--mu:#445566;--wh:#ffffff;
  --f:'Segoe UI',system-ui,sans-serif
}
body{background:var(--bg);color:var(--tx);font-family:var(--f);min-height:100vh}
a{text-decoration:none}
header{display:flex;align-items:center;justify-content:space-between;
  padding:12px 22px;background:var(--s);border-bottom:1px solid var(--b)}
.logo{display:flex;align-items:center;gap:10px}
.logo-ico{width:34px;height:34px;background:linear-gradient(135deg,var(--cy),#005fa3);
  border-radius:9px;display:flex;align-items:center;justify-content:center;font-size:18px}
.logo h1{font-size:15px;font-weight:700;color:var(--wh)}
nav{display:flex;gap:6px}
nav a{padding:5px 13px;border:1px solid var(--b);color:var(--tx);border-radius:8px;
  font-size:12px;transition:.15s}
nav a:hover,nav a.act{border-color:var(--cy);color:var(--cy)}
main{max-width:640px;margin:0 auto;padding:22px 18px;display:flex;flex-direction:column;gap:16px}
.card{background:var(--c);border:1px solid var(--b);border-radius:14px;padding:20px}
.ct{font-size:10px;font-weight:700;letter-spacing:1.6px;text-transform:uppercase;
  color:var(--mu);margin-bottom:16px}
.fg{display:flex;flex-direction:column;gap:5px;margin-bottom:14px}
.fg:last-of-type{margin-bottom:0}
label{font-size:12px;font-weight:600;color:var(--mu);letter-spacing:.3px}
.hint{font-size:11px;color:var(--mu);margin-top:2px;line-height:1.4}
input,select{width:100%;background:var(--s);border:1px solid var(--b);color:var(--tx);
  border-radius:9px;padding:9px 13px;font-size:13px;outline:none;font-family:var(--f);
  transition:.15s}
input:focus,select:focus{border-color:var(--cy)}
select option{background:var(--c)}
.btnrow{display:flex;gap:10px;flex-wrap:wrap;margin-top:4px}
.btn{padding:10px 20px;border:none;border-radius:9px;font-size:13px;
  font-weight:600;cursor:pointer;transition:.15s;display:flex;align-items:center;gap:6px}
.bc{background:var(--cy);color:#000}.bc:hover{filter:brightness(1.15)}
.bg{background:var(--gr);color:#000}.bg:hover{filter:brightness(1.15)}
.br{background:var(--re);color:#fff}.br:hover{filter:brightness(1.2)}
.bout{background:transparent;color:var(--tx);border:1px solid var(--b)}
.bout:hover{border-color:var(--cy);color:var(--cy)}
/* Toast */
#toast{display:none;position:fixed;bottom:22px;left:50%;transform:translateX(-50%);
  background:var(--c);border:1px solid var(--b);border-radius:10px;
  padding:11px 22px;font-size:13px;z-index:500;box-shadow:0 8px 32px rgba(0,0,0,.6)}
#toast.ok{border-color:var(--gr);color:var(--gr)}
#toast.er{border-color:var(--re);color:var(--re)}
#toast.in{border-color:var(--cy);color:var(--cy)}
.divider{height:1px;background:var(--b);margin:4px 0 14px}
</style></head><body>
<header>
  <div class="logo">
    <div class="logo-ico">&#x2665;</div>
    <div><h1>Health Station &mdash; Settings</h1></div>
  </div>
  <nav>
    <a href="/">&#x1F3E0; Dashboard</a>
    <a href="/settings" class="act">&#x2699;&#xFE0F; Settings</a>
  </nav>
</header>
<div id="toast"></div>
<main>

<!-- WiFi -->
<div class="card">
  <div class="ct">&#x1F4F6; WiFi Network <span style="font-size:10px;color:var(--re);font-weight:400">(reboot to apply)</span></div>
  <div class="fg">
    <label>SSID (Network Name)</label>
    <input type="text" id="wifiSSID" placeholder="Your WiFi name">
  </div>
  <div class="fg">
    <label>Password</label>
    <input type="password" id="wifiPass" value="••••••••" placeholder="Leave as ••••••••  to keep current">
    <span class="hint">Password is never sent back to the browser. Type a new one to change it.</span>
  </div>
</div>

<!-- Google STT -->
<div class="card">
  <div class="ct">&#x1F3A4; Google Speech-to-Text</div>
  <div class="fg">
    <label>API Key</label>
    <input type="text" id="apiKey" placeholder="AIzaSy...">
    <span class="hint">Get a free key at <strong>console.cloud.google.com</strong> → Enable Speech-to-Text API → Create credentials</span>
  </div>
  <div class="divider"></div>
  <div class="fg">
    <label>Language</label>
    <select id="language">
      <option value="en-IN" )RAW";

  h += selEnIN + R"RAW(>English (India) — en-IN</option>
      <option value="en-US" )RAW";
  h += selEnUS + R"RAW(>English (US) — en-US</option>
      <option value="en-GB" )RAW";
  h += selEnGB + R"RAW(>English (UK) — en-GB</option>
      <option value="ta-IN" )RAW";
  h += selTaIN + R"RAW(>Tamil — ta-IN</option>
      <option value="hi-IN" )RAW";
  h += selHiIN + R"RAW(>Hindi — hi-IN</option>
    </select>
  </div>
  <div class="fg">
    <label>Recording Duration (seconds)</label>
    <input type="number" id="recordSec" value=")RAW";
  h += String(cfg.recordSec);
  h += R"RAW(" min="2" max="8">
    <span class="hint">2–8 seconds. Longer = better accuracy, slower response.</span>
  </div>
</div>

<!-- Height sensor -->
<div class="card">
  <div class="ct">&#x1F4CF; Height Sensor (HC-SR04)</div>
  <div class="fg">
    <label>Sensor Height from Floor (cm)</label>
    <input type="number" id="sensorH" value=")RAW";
  h += String(cfg.sensorH);
  h += R"RAW(" min="100" max="300">
    <span class="hint">Physically measure the distance from the floor to the face of your HC-SR04. Person height = this value minus sensor reading.</span>
  </div>
</div>

<!-- Printer -->
<div class="card">
  <div class="ct">&#x1F5A8; Thermal Printer (RP203) <span style="font-size:10px;color:var(--re);font-weight:400">(reboot to apply)</span></div>
  <div class="fg">
    <label>Baud Rate</label>
    <select id="printerBaud">
      <option value="9600" )RAW";
  h += sel9600 + R"RAW(>9600 — default for most RP203</option>
      <option value="19200" )RAW";
  h += sel19200 + R"RAW(>19200</option>
      <option value="38400" )RAW";
  h += sel38400 + R"RAW(>38400</option>
      <option value="115200" )RAW";
  h += sel115k + R"RAW(>115200</option>
    </select>
    <span class="hint">If printout is garbled, try 19200 or 38400. Boot with BTN2 held for printer self-test.</span>
  </div>
</div>

<!-- Time -->
<div class="card">
  <div class="ct">&#x1F552; Time &amp; Region</div>
  <div class="fg">
    <label>NTP Timezone Offset (seconds from UTC)</label>
    <input type="number" id="ntpOffset" value=")RAW";
  h += String(cfg.ntpOffset);
  h += R"RAW(">
    <span class="hint">IST = 19800 &nbsp;|&nbsp; UTC = 0 &nbsp;|&nbsp; EST = −18000 &nbsp;|&nbsp; PST = −28800 &nbsp;|&nbsp; CET = 3600</span>
  </div>
</div>

<!-- Buttons -->
<div class="btnrow">
  <button class="btn bc" onclick="saveAll()">&#x1F4BE; Save Settings</button>
  <button class="btn bg" onclick="saveAndReboot()">&#x21BA; Save &amp; Reboot</button>
  <button class="btn bout" onclick="loadCurrent()">&#x21BB; Reload</button>
  <button class="btn br" onclick="resetDefs()">&#x26A0; Reset Defaults</button>
</div>

</main>
<script>
const $=id=>document.getElementById(id);
function toast(msg,type='ok'){
  const t=$('toast');t.textContent=msg;t.className=type;t.style.display='block';
  clearTimeout(t._tm);t._tm=setTimeout(()=>t.style.display='none',3500);
}
function getVals(){
  return{
    wifiSSID:$('wifiSSID').value,
    wifiPass:$('wifiPass').value,
    apiKey:$('apiKey').value,
    language:$('language').value,
    recordSec:parseInt($('recordSec').value)||4,
    sensorH:parseInt($('sensorH').value)||200,
    printerBaud:parseInt($('printerBaud').value)||9600,
    ntpOffset:parseInt($('ntpOffset').value)||19800
  };
}
async function loadCurrent(){
  try{
    const r=await fetch('/api/settings');const d=await r.json();
    $('wifiSSID').value=d.wifiSSID||'';
    $('wifiPass').value='••••••••';
    $('apiKey').value=d.apiKey||'';
    $('language').value=d.language||'en-IN';
    $('recordSec').value=d.recordSec||4;
    $('sensorH').value=d.sensorH||200;
    $('printerBaud').value=d.printerBaud||9600;
    $('ntpOffset').value=d.ntpOffset||19800;
    toast('Settings loaded','in');
  }catch(e){toast('Load failed: '+e,'er');}
}
async function saveAll(){
  try{
    const r=await fetch('/api/settings',{method:'POST',
      headers:{'Content-Type':'application/json'},body:JSON.stringify(getVals())});
    const d=await r.json();
    toast(d.note||'Saved!', r.ok?'ok':'er');
  }catch(e){toast('Save failed: '+e,'er');}
}
async function saveAndReboot(){
  await saveAll();
  setTimeout(async()=>{
    await fetch('/api/reboot',{method:'POST'});
    toast('Rebooting... redirecting in 6s','in');
    setTimeout(()=>location.href='/',6000);
  },600);
}
async function resetDefs(){
  if(!confirm('Reset all settings to factory defaults?'))return;
  await fetch('/api/settings',{method:'POST',
    headers:{'Content-Type':'application/json'},
    body:JSON.stringify({
      wifiSSID:')RAW";
  h += String(DEF_WIFI_SSID) + "',wifiPass:'";
  h += String(DEF_WIFI_PASS) + "',apiKey:'";
  h += String(DEF_API_KEY)   + "',language:'";
  h += String(DEF_LANGUAGE)  + "',sensorH:";
  h += String(DEF_SENSOR_H)  + ",recordSec:";
  h += String(DEF_RECORD_SEC) + ",printerBaud:";
  h += String(DEF_PRINTER_BAUD) + ",ntpOffset:";
  h += String(DEF_NTP_OFFSET);
  h += R"RAW(})});
  toast('Defaults restored','ok');
  setTimeout(()=>loadCurrent(),500);
}
loadCurrent();
</script></body></html>)RAW";
  return h;
}

// ════════════════════════════════════════════════════════════
//  MEASURE WORKFLOW
// ════════════════════════════════════════════════════════════
void doMeasure(bool fromWeb = false, String nameOverride = "") {
  Serial.println("[FLOW] ── Measure start ──");
  sendSSE("status","Measuring...");

  // Step 1: Name
  sendSSE("step","{\"id\":\"voice\",\"state\":\"start\"}");
  String name;
  if (nameOverride.length() > 0) {
    name = capitalizeWords(nameOverride);
    drawListeningScreen();
  } else {
    drawListeningScreen();
    name = recordName();
    if (!name.length()) name = "Unknown";
  }
  pat.name = name;
  sendSSE("step","{\"id\":\"voice\",\"state\":\"done\"}");
  Serial.printf("[FLOW] Name: \"%s\"\n", name.c_str());

  // Step 2: Height
  sendSSE("step","{\"id\":\"height\",\"state\":\"start\"}");
  showStatus("Measuring height...", C_CYAN);
  pat.heightCm = measureHeight();
  sendSSE("step","{\"id\":\"height\",\"state\":\"done\"}");
  Serial.printf("[FLOW] Height: %.1fcm\n", pat.heightCm);

  // Step 3: Weight
  sendSSE("step","{\"id\":\"weight\",\"state\":\"start\"}");
  showStatus("Reading weight...", C_CYAN);
  pat.weightKg = readWeight();
  sendSSE("step","{\"id\":\"weight\",\"state\":\"done\"}");
  Serial.printf("[FLOW] Weight: %.2fkg\n", pat.weightKg);

  // Step 4: BMI
  sendSSE("step","{\"id\":\"bmi\",\"state\":\"start\"}");
  if (pat.heightCm > 0 && pat.weightKg > 0) {
    float hm = pat.heightCm / 100.0f;
    pat.bmi   = pat.weightKg / (hm * hm);
    pat.bmiCat = bmiCat(pat.bmi);
  } else {
    pat.bmi = 0; pat.bmiCat = "N/A";
  }
  pat.timestamp = getTS();
  pat.ready = true;
  sendSSE("step","{\"id\":\"bmi\",\"state\":\"done\"}");
  Serial.printf("[FLOW] BMI: %.1f (%s)\n", pat.bmi, pat.bmiCat.c_str());

  // SSE result
  DynamicJsonDocument rd(512);
  rd["name"]=pat.name; rd["heightCm"]=pat.heightCm;
  rd["weightKg"]=pat.weightKg; rd["bmi"]=pat.bmi;
  rd["bmiCat"]=pat.bmiCat; rd["ts"]=pat.timestamp;
  String rj; serializeJson(rd,rj);
  sendSSE("result",rj);

  drawResultScreen();
}

// ════════════════════════════════════════════════════════════
//  I2S
// ════════════════════════════════════════════════════════════
void i2sInit() {
  i2s_config_t cfg2 = {
    .mode                 = (i2s_mode_t)(I2S_MODE_MASTER|I2S_MODE_RX),
    .sample_rate          = SAMPLE_RATE,
    .bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count        = I2S_DMA_BUF_COUNT,
    .dma_buf_len          = I2S_DMA_BUF_LEN,
    .use_apll             = false,
    .tx_desc_auto_clear   = false,
    .fixed_mclk           = 0
  };
  i2s_pin_config_t pins = {
    .bck_io_num   = I2S_SCK,
    .ws_io_num    = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num  = I2S_SD
  };
  esp_err_t e = i2s_driver_install(I2S_PORT, &cfg2, 0, NULL);
  if (e!=ESP_OK) Serial.printf("[I2S]  install error 0x%x\n",e);
  e = i2s_set_pin(I2S_PORT, &pins);
  if (e!=ESP_OK) Serial.printf("[I2S]  set_pin error 0x%x\n",e);
  i2s_zero_dma_buffer(I2S_PORT);
}

bool micTest() {
  size_t goal = SAMPLE_RATE * sizeof(int16_t);  // 1 second
  int16_t* tb = (int16_t*)malloc(goal);
  if (!tb) return false;
  memset(tb, 0, goal);
  size_t got=0, br=0;
  unsigned long t0=millis();
  while(got<goal && millis()-t0<3000){
    size_t chunk=min((size_t)(I2S_DMA_BUF_LEN*sizeof(int16_t)),goal-got);
    if(i2s_read(I2S_PORT,(uint8_t*)tb+got,chunk,&br,100)==ESP_OK) got+=br;
    yield();
  }
  int nz=0; int32_t pk=0;
  for(int i=0;i<(int)(got/2);i++){
    if(tb[i]!=0) nz++;
    int32_t a=abs((int32_t)tb[i]); if(a>pk) pk=a;
  }
  free(tb);
  float pct=got>0?(nz*100.0f/(got/2)):0;
  Serial.printf("[MIC]  Non-zero:%.1f%%  Peak:%d\n",pct,(int)pk);
  if(pct<5){
    Serial.println("[MIC]  FAIL: check VDD=3.3V L/R=GND SCK=41 WS=42 SD=2");
  }
  return pct>5.0f;
}

String recordName() {
  size_t goal = (size_t)(SAMPLE_RATE * cfg.recordSec) * sizeof(int16_t);
  size_t got=0, br=0;
  uint8_t* raw=(uint8_t*)audioBuf;
  Serial.printf("[MIC]  Recording %ds (%u bytes)...\n",cfg.recordSec,(unsigned)goal);
  Serial.printf("[MEM]  Heap before record: %u\n",ESP.getFreeHeap());
  unsigned long t0=millis();
  while(got<goal){
    size_t chunk=min((size_t)(I2S_DMA_BUF_LEN*sizeof(int16_t)),goal-got);
    esp_err_t e=i2s_read(I2S_PORT,raw+got,chunk,&br,pdMS_TO_TICKS(200));
    if(e==ESP_OK && br>0) got+=br;
    else if(e!=ESP_OK) Serial.printf("[MIC]  i2s_read 0x%x\n",e);
    yield();
    if(millis()-t0>((unsigned)cfg.recordSec*1000+2000)) break;
  }
  int nz=0; int32_t pk=0; int smp=got/2;
  for(int i=0;i<smp;i++){
    if(audioBuf[i]!=0) nz++;
    int32_t a=abs((int32_t)audioBuf[i]); if(a>pk) pk=a;
  }
  Serial.printf("[MIC]  Got %u bytes  NZ:%d/%d  Peak:%d  Heap:%u\n",
    (unsigned)got,nz,smp,(int)pk,ESP.getFreeHeap());
  if(nz<smp/20) Serial.println("[MIC]  WARNING: low signal");
  if(!wifiOK){ showStatus("No WiFi!",C_RED); delay(1500); return ""; }
  showStatus("Processing voice...",C_YELLOW);
  return sendSTT(raw, got);
}

// ════════════════════════════════════════════════════════════
//  GOOGLE STT — raw PCM, no WAV, no second malloc
// ════════════════════════════════════════════════════════════
String sendSTT(uint8_t* pcm, size_t len) {
  Serial.printf("[STT]  Heap before b64: %u\n",ESP.getFreeHeap());
  String b64 = b64Enc(pcm, len);
  Serial.printf("[STT]  b64 len=%u  Heap after b64: %u\n",b64.length(),ESP.getFreeHeap());
  if(!b64.length()){ Serial.println("[STT]  b64 empty"); return ""; }

  String payload =
    "{\"config\":{\"encoding\":\"LINEAR16\",\"sampleRateHertz\":16000,"
    "\"languageCode\":\"" + cfg.language + "\",\"model\":\"default\"},"
    "\"audio\":{\"content\":\"" + b64 + "\"}}";
  b64 = String();  // free ~171KB before HTTP

  Serial.printf("[STT]  Payload %u bytes  Heap: %u\n",
    payload.length(),ESP.getFreeHeap());

  WiFiClientSecure cl; cl.setInsecure();
  HTTPClient http;
  String url = "https://speech.googleapis.com/v1/speech:recognize?key=" + cfg.apiKey;
  http.begin(cl, url);
  http.addHeader("Content-Type","application/json");
  http.setTimeout(25000);
  Serial.println("[STT]  POSTing...");
  yield();
  int code = http.POST(payload);
  payload = String();  // free immediately
  Serial.printf("[STT]  HTTP %d  Heap: %u\n", code, ESP.getFreeHeap());

  String result="";
  if(code==200){
    String resp=http.getString();
    Serial.println("[STT]  Response: "+resp);
    DynamicJsonDocument doc(4096);
    if(deserializeJson(doc,resp)==DeserializationError::Ok){
      if(doc["results"][0]["alternatives"][0]["transcript"].is<const char*>()){
        result=doc["results"][0]["alternatives"][0]["transcript"].as<String>();
        float cf=doc["results"][0]["alternatives"][0]["confidence"]|0.0f;
        Serial.printf("[STT]  Transcript: \"%s\"  conf=%.2f\n",result.c_str(),cf);
        result=capitalizeWords(result);
      } else {
        Serial.println("[STT]  No transcript");
        if(doc.containsKey("error"))
          Serial.println("[STT]  API error: "+doc["error"]["message"].as<String>());
      }
    }
  } else if(code==403){
    Serial.println("[STT]  403 — Bad API key. Go to Settings to fix it.");
  } else {
    Serial.printf("[STT]  HTTP %d: %s\n",code,http.getString().c_str());
  }
  http.end();
  return result;
}

// ════════════════════════════════════════════════════════════
//  API SELF TEST (hold BTN3 at boot)
// ════════════════════════════════════════════════════════════
void apiTest() {
  Serial.println("[API]  === Google STT API Test ===");
  tft.fillScreen(C_BG);
  tft.setTextColor(C_YELLOW); tft.setTextSize(1);
  tft.setCursor(10,10); tft.print("Google STT API Test");

  if(!wifiOK){ Serial.println("[API]  No WiFi"); return; }

  // 1-second silent PCM (zeros)
  size_t pcmLen = SAMPLE_RATE * sizeof(int16_t);
  uint8_t* pcm  = (uint8_t*)calloc(pcmLen,1);
  if(!pcm){ Serial.println("[API]  calloc fail"); return; }

  String b64 = b64Enc(pcm, pcmLen);
  free(pcm);
  String payload =
    "{\"config\":{\"encoding\":\"LINEAR16\",\"sampleRateHertz\":16000,"
    "\"languageCode\":\"" + cfg.language + "\"},"
    "\"audio\":{\"content\":\"" + b64 + "\"}}";
  b64 = String();

  tft.setCursor(10,30); tft.setTextColor(C_WHITE);
  tft.print("POSTing to Google...");

  WiFiClientSecure cl; cl.setInsecure();
  HTTPClient http;
  String url = "https://speech.googleapis.com/v1/speech:recognize?key=" + cfg.apiKey;
  http.begin(cl,url);
  http.addHeader("Content-Type","application/json");
  http.setTimeout(20000);
  int code = http.POST(payload);
  String body = http.getString();
  http.end();

  Serial.printf("[API]  HTTP %d\n[API]  Body: %s\n",code,body.c_str());
  tft.setCursor(10,55);
  if(code==200){
    tft.setTextColor(C_GREEN); tft.print("HTTP 200 — API key VALID!");
    Serial.println("[API]  PASS — API key is valid");
  } else if(code==403){
    tft.setTextColor(C_RED); tft.print("HTTP 403 — BAD API KEY");
    Serial.println("[API]  FAIL — Go to Settings page to update API key");
  } else if(code==400){
    tft.setTextColor(C_ORANGE); tft.print("HTTP 400 — check key/format");
  } else {
    tft.setTextColor(C_RED); tft.printf("HTTP %d — see Serial",code);
  }
  tft.setTextColor(C_DKGRAY); tft.setCursor(10,80);
  tft.print("Settings: http://"); tft.print(WiFi.localIP().toString()); tft.print("/settings");
  tft.setCursor(10,100); tft.print("Continuing in 5s...");
  delay(5000);
}

// ════════════════════════════════════════════════════════════
//  HEIGHT SENSOR
// ════════════════════════════════════════════════════════════
float measureHeight() {
  float readings[5]; int valid=0;
  Serial.printf("[HC-SR04] 5 pings  sensor@%dcm:\n",cfg.sensorH);
  for(int i=0;i<5;i++){
    digitalWrite(TRIG_PIN,LOW); delayMicroseconds(2);
    digitalWrite(TRIG_PIN,HIGH); delayMicroseconds(10);
    digitalWrite(TRIG_PIN,LOW);
    long dur=pulseIn(ECHO_PIN,HIGH,30000);
    if(dur>0){
      float dist=dur*SOUND_US;
      float h=cfg.sensorH-dist;
      Serial.printf("  [%d] dur=%ldus dist=%.1f h=%.1f",i+1,dur,dist,h);
      if(h>=MIN_H_CM && h<=MAX_H_CM){ readings[valid++]=h; Serial.println(" ✓"); }
      else Serial.printf(" ✗ (range %d-%d)\n",MIN_H_CM,MAX_H_CM);
    } else {
      Serial.printf("  [%d] TIMEOUT\n",i+1);
    }
    delay(60);
  }
  if(valid==0){
    Serial.println("[HC-SR04] 0 valid — check wiring:");
    Serial.printf("  TRIG→GPIO%d  ECHO→GPIO%d  VCC=5V  GND=GND\n",TRIG_PIN,ECHO_PIN);
    Serial.printf("  sensorH=%d — update in Settings page\n",cfg.sensorH);
    return 0;
  }
  float sum=0; for(int i=0;i<valid;i++) sum+=readings[i];
  float avg=sum/valid;
  Serial.printf("[HC-SR04] avg=%.1fcm (%d readings)\n",avg,valid);
  return avg;
}

// ════════════════════════════════════════════════════════════
//  WEIGHT (UART scale  [+001.165])
// ════════════════════════════════════════════════════════════
float readWeight() {
  ScaleSerial.flush();
  String raw="";
  unsigned long t0=millis();
  Serial.println("[SCALE] Waiting...");
  while(millis()-t0<3000){
    while(ScaleSerial.available()){
      char c=ScaleSerial.read(); raw+=c;
      if(c==']'){
        Serial.printf("[SCALE] Pkt: \"%s\"\n",raw.c_str());
        int lb=raw.lastIndexOf('[');
        if(lb>=0){
          String pkt=raw.substring(lb+1,raw.length()-1); pkt.trim();
          bool neg=pkt.startsWith("-");
          if(pkt.startsWith("+")||pkt.startsWith("-")) pkt=pkt.substring(1);
          float w=pkt.toFloat(); if(neg) w=-w;
          Serial.printf("[SCALE] Parsed: %.3fkg\n",w);
          if(w>=0&&w<300) return w;
        }
        raw="";
      }
    }
    delay(10);
  }
  Serial.println("[SCALE] TIMEOUT");
  return 0;
}

// ════════════════════════════════════════════════════════════
//  PRINTER  (full byte-level debug from v3)
// ════════════════════════════════════════════════════════════
void prByte(uint8_t b){
  PrinterSerial.write(b); prTxBytes++;
  if(b>=0x20&&b<0x7F) Serial.printf("  TX[0x%02X]'%c'\n",b,(char)b);
  else                 Serial.printf("  TX[0x%02X](ctrl)\n",b);
}
void prStr(const char* s){ while(*s) prByte((uint8_t)*s++); }
void prDrainRx(uint16_t ms){
  unsigned long t=millis(); int n=0;
  while(millis()-t<ms){
    while(PrinterSerial.available()){
      uint8_t b=PrinterSerial.read(); n++;
      Serial.printf("  RX[0x%02X]'%c'\n",b,(b>=0x20&&b<0x7F)?(char)b:'.');
    }
  }
  if(!n) Serial.printf("[PR]  No RX in %dms (normal)\n",ms);
}
void prInit(){
  Serial.println("[PR]  CMD: ESC @");
  prByte(0x1B); prByte(0x40); prDrainRx(100);
}
void prAlign(uint8_t a){
  static const char* nm[]={"LEFT","CENTER","RIGHT"};
  Serial.printf("[PR]  CMD: ESC a %d (%s)\n",a,a<3?nm[a]:"?");
  prByte(0x1B); prByte(0x61); prByte(a);
}
void prBold(bool on){
  Serial.printf("[PR]  CMD: ESC E %d (bold %s)\n",on?1:0,on?"ON":"OFF");
  prByte(0x1B); prByte(0x45); prByte(on?1:0);
}
void prLn(String s){
  Serial.printf("[PR]  LINE: \"%s\"\n",s.c_str());
  prStr(s.c_str()); prByte(0x0D); prByte(0x0A);
  delay(50); prDrainRx(20);
}
void prFeed(uint8_t n){
  Serial.printf("[PR]  CMD: ESC d %d\n",n);
  prByte(0x1B); prByte(0x64); prByte(n);
  delay(n*40);
}

void doPrint() {
  prTxBytes=0;
  Serial.println("\n[PR]  ═══ PRINT JOB ═══");
  Serial.printf("[PR]  %s  H=%.1f  W=%.2f  BMI=%.1f (%s)\n",
    pat.name.c_str(),pat.heightCm,pat.weightKg,pat.bmi,pat.bmiCat.c_str());
  Serial.printf("[PR]  UART TX buf free: %d\n",PrinterSerial.availableForWrite());
  showStatus("Printing...",C_GREEN);

  prInit(); delay(200);
  prBold(true); prAlign(1);
  prLn("===========================");
  prLn("   HEALTH STATION REPORT   ");
  prLn("===========================");
  prBold(false); prLn("");
  prAlign(0);
  prLn("Date    : "+pat.timestamp);
  prLn("Patient : "+pat.name);
  prLn(pat.heightCm>0 ? "Height  : "+String(pat.heightCm,1)+" cm" : "Height  : --");
  prLn(pat.weightKg>0 ? "Weight  : "+String(pat.weightKg,2)+" kg" : "Weight  : --");
  if(pat.bmi>0){
    prLn("BMI     : "+String(pat.bmi,1));
    prLn("Status  : "+pat.bmiCat);
  }
  prLn(""); prAlign(1);
  prLn("---------------------------");
  prLn("   Thank You!   ");
  prLn("---------------------------");
  prFeed(4);

  Serial.printf("[PR]  Total TX bytes: %u\n",prTxBytes);
  if(prTxBytes==0){
    Serial.println("[PR]  !! 0 bytes — UART not working");
    Serial.println("[PR]     Check TX=GPIO16 → printer RX");
    Serial.println("[PR]     Hold BTN2 on boot for printer self-test");
  } else {
    Serial.println("[PR]  Job done. If nothing printed:");
    Serial.println("[PR]    1. VIN needs 5-9V @ 1.5A+ (not ESP 3.3V)");
    Serial.println("[PR]    2. Try baud 19200/38400 in Settings page");
    Serial.println("[PR]    3. Swap TX/RX (GPIO15↔16)");
  }
  showStatus("Print done!",C_GREEN);
  delay(1500); drawResultScreen();
}

void printerSelfTest() {
  Serial.println("\n[PR]  ═══ PRINTER SELF-TEST ═══");
  tft.fillScreen(C_BG);
  tft.setTextColor(C_YELLOW); tft.setTextSize(1);
  tft.setCursor(10,10); tft.print("Printer Self-Test");

  Serial.printf("[PR]  availableForWrite: %d\n",PrinterSerial.availableForWrite());

  // Phase 1: raw ASCII (no ESC/POS)
  Serial.println("[PR]  Phase 1: Raw ASCII");
  tft.setCursor(10,30); tft.setTextColor(C_WHITE); tft.print("Sending raw ASCII...");
  const char* lines[]={
    "--------------------------------\r\n",
    "  RP203 UART TEST\r\n",
    "  If you see this: UART works!\r\n",
    "  TX=GPIO16  Baud=",nullptr
  };
  for(int i=0;lines[i];i++) PrinterSerial.print(lines[i]);
  PrinterSerial.println(cfg.printerBaud);
  PrinterSerial.print("--------------------------------\r\n\r\n\r\n");
  delay(300);

  // Phase 2: ESC/POS
  Serial.println("[PR]  Phase 2: ESC/POS");
  tft.setCursor(10,50); tft.print("ESC/POS test...");
  prTxBytes=0;
  prInit(); delay(200);
  prAlign(1); prBold(true);
  prLn("  ESC/POS TEST OK  ");
  prBold(false);
  prLn("ESC@ ESC-a ESC-E all sent");
  prFeed(3);
  Serial.printf("[PR]  ESC/POS bytes: %u\n",prTxBytes);

  tft.setCursor(10,80); tft.setTextColor(C_CYAN);
  tft.print("Check Serial for details");
  tft.setCursor(10,100); tft.setTextColor(C_DKGRAY);
  tft.print("Or go to /settings to change baud");
  tft.setCursor(10,120); tft.print("Continuing in 5s...");
  Serial.println("[PR]  If garbled: wrong baud. Change in Settings page.");
  delay(5000);
}

// ════════════════════════════════════════════════════════════
//  TFT UI
// ════════════════════════════════════════════════════════════
void drawSplash() {
  tft.fillScreen(C_BG);
  tft.setTextColor(C_ACCENT); tft.setTextSize(3);
  tft.setCursor(55,70); tft.print("HEALTH");
  tft.setCursor(40,110); tft.print("STATION");
  tft.setTextColor(C_CYAN); tft.setTextSize(1);
  tft.setCursor(80,155); tft.print("v4 IoT — Web Dashboard");
  tft.setTextColor(C_DKGRAY); tft.setCursor(65,175);
  tft.print("ESP32-S3 Health Monitor");
  delay(1800);
}

void drawIdleScreen() {
  tft.fillScreen(C_BG);
  // Title bar
  tft.fillRect(0,0,320,30,C_PANEL);
  tft.setTextColor(C_ACCENT); tft.setTextSize(2);
  tft.setCursor(60,7); tft.print("HEALTH STATION");

  // WiFi status row — more informative than before
  tft.setTextSize(1);
  if (wifiOK) {
    tft.setTextColor(C_GREEN);
    tft.setCursor(8, 36);
    tft.print("http://");
    tft.print(WiFi.localIP().toString());
    tft.setTextColor(C_DKGRAY);
    tft.setCursor(250, 36);
    tft.printf("RSSI:%ddBm", WiFi.RSSI());
  } else {
    tft.setTextColor(C_RED);
    tft.setCursor(8, 36);
    tft.print("No WiFi — check SSID/pass (Settings page)");
  }

  int y = 52;
  drawBtnCard(10, y,      300, 42, "BTN1", "Listen + Measure", C_CYAN);
  drawBtnCard(10, y + 48, 300, 42, "BTN2", "Print Last Data",  C_GREEN);
  drawBtnCard(10, y + 96, 300, 42, "BTN3", "Clear / Reset",    C_ORANGE);

  tft.setTextColor(C_DKGRAY); tft.setTextSize(1);
  tft.setCursor(8, 224);
  tft.print("Boot: BTN2=PrinterTest  BTN3=APITest");
}

void drawBtnCard(int x,int y,int w,int h,String tag,String desc,uint16_t col){
  tft.drawRect(x,y,w,h,col);
  tft.fillRect(x+1,y+1,4,h-2,col);
  tft.setTextColor(col); tft.setTextSize(1);
  tft.setCursor(x+12,y+7); tft.print("["+tag+"]");
  tft.setTextColor(C_WHITE); tft.setCursor(x+12,y+22); tft.print(desc);
}

void drawListeningScreen() {
  tft.fillScreen(C_BG);
  tft.fillRect(0,0,320,30,C_PANEL);
  tft.setTextColor(C_ACCENT); tft.setTextSize(2);
  tft.setCursor(60,7); tft.print("HEALTH STATION");
  int cx=160,cy=110;
  tft.drawCircle(cx,cy,35,C_RED);
  tft.drawCircle(cx,cy,45,0xF8C0);
  tft.drawCircle(cx,cy,55,0xF880);
  tft.fillCircle(cx,cy,28,C_RED);
  tft.setTextColor(C_WHITE); tft.setTextSize(3);
  tft.setCursor(cx-10,cy-13); tft.print("MIC");
  tft.setTextColor(C_YELLOW); tft.setTextSize(2);
  tft.setCursor(55,178); tft.print("LISTENING...");
  tft.setTextColor(C_LTGRAY); tft.setTextSize(1);
  tft.setCursor(52,205); tft.print("Please say your name clearly");
  delay(300);
}

void drawResultScreen() {
  tft.fillScreen(C_BG);
  tft.fillRect(0,0,320,30,C_PANEL);
  tft.setTextColor(C_ACCENT); tft.setTextSize(2);
  tft.setCursor(60,7); tft.print("HEALTH STATION");
  // Name band
  tft.fillRect(0,32,320,26,0x2104);
  tft.setTextColor(C_WHITE); tft.setTextSize(2);
  int nx=max(2,(int)(160-(int)pat.name.length()*6));
  tft.setCursor(nx,38); tft.print(pat.name);
  tft.drawFastHLine(0,60,320,C_DKGRAY);
  // Metric boxes
  metricBox(8,63,145,80,"HEIGHT",
    pat.heightCm>0?String(pat.heightCm,1)+" cm":"--- cm",C_CYAN);
  metricBox(163,63,149,80,"WEIGHT",
    pat.weightKg>0?String(pat.weightKg,2)+" kg":"--- kg",C_GREEN);
  // BMI box
  uint16_t bc=C_GREEN;
  if(pat.bmi>0){
    if(pat.bmi<18.5) bc=C_YELLOW;
    else if(pat.bmi<25) bc=C_GREEN;
    else if(pat.bmi<30) bc=C_ORANGE;
    else bc=C_RED;
  }
  tft.drawRect(8,150,304,60,bc);
  tft.fillRect(9,151,302,58,0x1082);
  tft.setTextColor(bc); tft.setTextSize(1);
  tft.setCursor(14,159); tft.print("BMI");
  tft.setTextSize(2); tft.setCursor(14,172);
  tft.print(pat.bmi>0 ? String(pat.bmi,1)+"  "+pat.bmiCat : "N/A");
  // Footer
  tft.fillRect(0,220,320,20,C_PANEL);
  tft.setTextColor(C_DKGRAY); tft.setTextSize(1);
  tft.setCursor(8,228); tft.print("BTN2:Print  BTN3:Clear");
  if(wifiOK){
    tft.setTextColor(C_CYAN);
    tft.setCursor(165,228); tft.print(WiFi.localIP().toString());
  }
}

void metricBox(int x,int y,int w,int h,String lbl,String val,uint16_t col){
  tft.drawRect(x,y,w,h,col);
  tft.fillRect(x+1,y+1,w-2,h-2,0x1082);
  tft.setTextColor(col); tft.setTextSize(1);
  tft.setCursor(x+6,y+8); tft.print(lbl);
  tft.setTextColor(C_WHITE); tft.setTextSize(2);
  int vx=x+max(4,(int)(w/2-(int)val.length()*6));
  tft.setCursor(vx,y+26); tft.print(val);
}

void showStatus(String msg,uint16_t col){
  tft.fillRect(0,210,320,30,C_PANEL);
  tft.setTextColor(col); tft.setTextSize(1);
  int sx=max(0,(int)(160-(int)msg.length()*3));
  tft.setCursor(sx,222); tft.print(msg);
}

void showError(String msg){
  tft.fillScreen(C_BG);
  tft.setTextColor(C_RED); tft.setTextSize(2);
  tft.setCursor(20,100); tft.print("ERROR:");
  tft.setTextColor(C_WHITE); tft.setTextSize(1);
  tft.setCursor(20,130); tft.print(msg);
}

// ════════════════════════════════════════════════════════════
//  HELPERS
// ════════════════════════════════════════════════════════════
void clearPat(){
  pat={};
  Serial.println("[STATE] Cleared");
}

String bmiCat(float b){
  if(b<18.5) return "Underweight";
  if(b<25.0) return "Normal";
  if(b<30.0) return "Overweight";
  return "Obese";
}

String capitalizeWords(String s){
  s.toLowerCase(); bool cap=true;
  for(int i=0;i<(int)s.length();i++){
    if(s[i]==' ') cap=true;
    else if(cap){ s[i]=toupper(s[i]); cap=false; }
  }
  return s;
}

String getTS(){
  struct tm ti;
  if(!getLocalTime(&ti)) return "N/A";
  char b[24]; strftime(b,sizeof(b),"%Y-%m-%d %H:%M:%S",&ti);
  return String(b);
}

void u32le(uint8_t* b,uint32_t v){
  b[0]=v;b[1]=v>>8;b[2]=v>>16;b[3]=v>>24;
}
void u16le(uint8_t* b,uint16_t v){
  b[0]=v;b[1]=v>>8;
}

static const char B64C[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
String b64Enc(const uint8_t* d,size_t n){
  String o; o.reserve(((n+2)/3)*4);
  for(size_t i=0;i<n;i+=3){
    uint8_t b0=d[i],b1=i+1<n?d[i+1]:0,b2=i+2<n?d[i+2]:0;
    o+=B64C[b0>>2];
    o+=B64C[((b0&3)<<4)|(b1>>4)];
    o+=i+1<n?B64C[((b1&0xF)<<2)|(b2>>6)]:'=';
    o+=i+2<n?B64C[b2&0x3F]:'=';
  }
  return o;
}
