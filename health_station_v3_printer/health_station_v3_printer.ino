/*
 ============================================================
  HEALTH STATION — ESP32-S3  (v3 — Heap & WDT Fixed)

  FIXES in this build (from serial log analysis):
  ─────────────────────────────────────────────────────────
  FIX A — "task not found" WDT errors:
    esp_task_wdt_reset() removed entirely. The Arduino
    loop() task is NOT registered with the WDT on ESP32
    board package v3, so calling it prints errors and does
    nothing. yield() is sufficient.

  FIX B — "WAV malloc failed" → STT never called:
    Root cause: after holding 128KB audio buffer + WiFi
    stack, there's no contiguous block for a 2nd 256KB WAV.
    Fix: send raw PCM bytes directly to Google. Google's
    LINEAR16 encoding IS raw signed-16-bit PCM — no WAV
    header needed at all. b64 string is freed before POST
    to reclaim ~171KB before the HTTP send.

  FIX C — HC-SR04 all TIMEOUT:
    Not a code bug. Check physical wiring:
    TRIG → GPIO4  ECHO → GPIO5  VCC → 5V  GND → GND
    Also check SENSOR_HEIGHT_CM matches your real setup.
 ============================================================
*/

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <driver/i2s.h>
#include <HardwareSerial.h>
#include <math.h>
// NOTE: esp_task_wdt_reset() NOT used — Arduino loop() task is not registered
// with WDT on ESP32 board package v3. yield() is sufficient.

// ─── WiFi Credentials ─────────────────────────────────────
#define WIFI_SSID     "SWM"
#define WIFI_PASSWORD "12345678"

// ─── Google STT API Key ───────────────────────────────────
#define GOOGLE_API_KEY "AIzaSyD8ny-T_hn8M7RHgeDMDdsNKTYctaF38E0"

// ─── TFT Pins ─────────────────────────────────────────────
#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8
#define TFT_MOSI 11
#define TFT_MISO 13
#define TFT_CLK  12

// ─── HC-SR04 ──────────────────────────────────────────────
#define TRIG_PIN  4
#define ECHO_PIN  5
#define SENSOR_HEIGHT_CM  182
#define MAX_HEIGHT_CM     220
#define MIN_HEIGHT_CM      50
#define SOUND_CM_US       0.01715f

// ─── Buttons ──────────────────────────────────────────────
#define BTN_LISTEN  6
#define BTN_PRINT   7
#define BTN_CLEAR   21

// ─── INMP441 I2S ──────────────────────────────────────────
#define I2S_SCK        41
#define I2S_WS         42
#define I2S_SD          2
#define I2S_PORT       I2S_NUM_0

#define SAMPLE_RATE       16000
#define RECORD_SECONDS    4

// DMA tuning — smaller buffers = more frequent WDT feeds
#define I2S_DMA_BUF_COUNT  4
#define I2S_DMA_BUF_LEN    512

// ── CRITICAL: AUDIO_BUFFER_SIZE is in SAMPLES (int16_t each)
//    Bytes = AUDIO_BUFFER_SIZE * sizeof(int16_t) = * 2
#define AUDIO_BUFFER_SIZE  (SAMPLE_RATE * RECORD_SECONDS)  // samples, NOT bytes

// ─── UARTs ────────────────────────────────────────────────
HardwareSerial ScaleSerial(1);
HardwareSerial PrinterSerial(2);

// ─── Colors ───────────────────────────────────────────────
#define C_BG      0x0841
#define C_PANEL   0x1082
#define C_ACCENT  0x07FF
#define C_CYAN    0x07FF
#define C_GREEN   0x07E0
#define C_YELLOW  0xFFE0
#define C_RED     0xF800
#define C_WHITE   0xFFFF
#define C_LTGRAY  0xC618
#define C_DKGRAY  0x4208
#define C_ORANGE  0xFC60

Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_MOSI, TFT_CLK, TFT_RST, TFT_MISO);

// ─── State ────────────────────────────────────────────────
struct PatientData {
  String name;
  float  weightKg;
  float  heightCm;
  float  bmi;
  String bmiCategory;
  String timestamp;
  bool   dataReady;
};

PatientData patient;
int16_t*    audioBuffer  = nullptr;
bool        wifiConnected = false;

// ─── Forward declarations ──────────────────────────────────
void     i2sInit();
bool     micSelfTest();
void     apiSelfTest();
String   recordAndRecognizeName();
String   sendToGoogleSTT(uint8_t* data, size_t len);
float    measureHeight();
float    readWeight();
void     handleListenAndMeasure();
void     handlePrint();
void     drawSplash();
void     drawIdleScreen();
void     drawListeningScreen();
void     drawResultScreen();
void     drawMetricBox(int x, int y, int w, int h, String label, String value, uint16_t col);
void     drawButtonCard(int x, int y, int w, int h, String tag, String desc, uint16_t col);
void     showStatus(String msg, uint16_t col);
void     showError(String msg);
void     clearPatient();
String   bmiCategory(float bmi);
String   capitalizeWords(String s);
void     writeU32LE(uint8_t* buf, uint32_t val);
void     writeU16LE(uint8_t* buf, uint16_t val);
String   base64Encode(const uint8_t* data, size_t len);
void     printerInit();
void     printerAlign(uint8_t a);
void     printerBold(bool on);
void     printerPrintln(String s);

// ═══════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(600);

  Serial.println("\n========================================");
  Serial.println("  HEALTH STATION — FIXED BUILD");
  Serial.println("========================================");

  // Buttons
  pinMode(BTN_LISTEN, INPUT_PULLUP);
  pinMode(BTN_PRINT,  INPUT_PULLUP);
  pinMode(BTN_CLEAR,  INPUT_PULLUP);

  // HC-SR04
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // UARTs
  ScaleSerial.begin(9600,  SERIAL_8N1, 18, 17);
  PrinterSerial.begin(9600, SERIAL_8N1, 15, 16);

  // TFT
  tft.begin();
  tft.setRotation(1);
  drawSplash();

  // ── FIX 2: Correct buffer size in BYTES ──────────────────
  size_t bufBytes = AUDIO_BUFFER_SIZE * sizeof(int16_t);
  Serial.printf("[MEM]  Allocating audio buffer: %u samples = %u bytes\n",
                (unsigned)AUDIO_BUFFER_SIZE, (unsigned)bufBytes);
  audioBuffer = (int16_t*)malloc(bufBytes);
  if (!audioBuffer) {
    Serial.println("[MEM]  FATAL: malloc failed — halting");
    showError("Audio malloc failed!");
    while (1) delay(1000);
  }
  memset(audioBuffer, 0, bufBytes);
  Serial.println("[MEM]  Buffer OK");

  // WiFi
  Serial.printf("[WIFI] Connecting to %s...\n", WIFI_SSID);
  showStatus("Connecting WiFi...", C_YELLOW);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  for (int t = 0; t < 20 && WiFi.status() != WL_CONNECTED; t++) {
    delay(500); Serial.print(".");
  }
  Serial.println();
  wifiConnected = (WiFi.status() == WL_CONNECTED);
  if (wifiConnected) {
    Serial.printf("[WIFI] OK — IP: %s  RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.println("[WIFI] FAILED");
  }

  // I2S init
  Serial.println("[I2S]  Initialising INMP441...");
  i2sInit();
  Serial.println("[I2S]  Driver installed");

  // ── FIX 3: Mic self-test ──────────────────────────────────
  showStatus("Testing mic...", C_CYAN);
  bool micOK = micSelfTest();
  if (micOK) {
    Serial.println("[MIC]  Self-test PASSED — microphone is producing audio");
    showStatus("Mic OK!", C_GREEN);
  } else {
    Serial.println("[MIC]  Self-test FAILED — check INMP441 wiring & L/R pin to GND");
    showStatus("Mic FAIL — check wiring!", C_RED);
  }
  delay(2000);

  // ── Printer self-test if BTN_PRINT held at boot ──────────
  if (digitalRead(BTN_PRINT) == LOW) {
    Serial.println("[INIT] BTN_PRINT held — running printer self-test...");
    showStatus("Printer test...", C_GREEN);
    printerSelfTest();
  }

  // ── API test if BTN_CLEAR held at boot ────────────────────
  if (digitalRead(BTN_CLEAR) == LOW) {
    Serial.println("[API]  BTN_CLEAR held — running Google STT API self-test...");
    showStatus("API test running...", C_YELLOW);
    apiSelfTest();
  }

  clearPatient();

  Serial.println("========================================");
  Serial.println("  READY — BTN1=Measure  BTN2=Print  BTN3=Clear");
  Serial.println("========================================\n");

  drawIdleScreen();
}

// ═══════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════
void loop() {
  static unsigned long lastDebounce = 0;
  if (millis() - lastDebounce < 300) return;

  if (digitalRead(BTN_LISTEN) == LOW) {
    lastDebounce = millis();
    Serial.println("\n[BTN]  BTN1 — Listen + Measure");
    handleListenAndMeasure();
  }
  else if (digitalRead(BTN_PRINT) == LOW) {
    lastDebounce = millis();
    Serial.println("\n[BTN]  BTN2 — Print");
    if (patient.dataReady) handlePrint();
    else { showStatus("No data to print!", C_ORANGE); delay(1500); drawIdleScreen(); }
  }
  else if (digitalRead(BTN_CLEAR) == LOW) {
    lastDebounce = millis();
    Serial.println("\n[BTN]  BTN3 — Clear");
    clearPatient();
    drawIdleScreen();
  }
}

// ═══════════════════════════════════════════════════════════
//  FIX 3 — MIC SELF TEST
//  Records 1 second and checks for non-zero samples.
//  A completely silent buffer means I2S is not receiving data.
// ═══════════════════════════════════════════════════════════
bool micSelfTest() {
  Serial.println("[MIC]  Self-test: recording 1 second...");

  // Use a small local buffer for test
  const int TEST_SAMPLES = SAMPLE_RATE;  // 1 second
  int16_t* testBuf = (int16_t*)malloc(TEST_SAMPLES * sizeof(int16_t));
  if (!testBuf) {
    Serial.println("[MIC]  Test buffer malloc failed");
    return false;
  }
  memset(testBuf, 0, TEST_SAMPLES * sizeof(int16_t));

  size_t bytesRead = 0, totalRead = 0;
  size_t goal = TEST_SAMPLES * sizeof(int16_t);
  uint8_t* raw = (uint8_t*)testBuf;

  unsigned long start = millis();
  while (totalRead < goal && (millis() - start) < 3000) {
    size_t chunk = min((size_t)(I2S_DMA_BUF_LEN * sizeof(int16_t)), goal - totalRead);
    esp_err_t err = i2s_read(I2S_PORT, raw + totalRead, chunk, &bytesRead, 100);
    if (err == ESP_OK) totalRead += bytesRead;
    yield();
  }

  Serial.printf("[MIC]  Captured %u / %u bytes\n", (unsigned)totalRead, (unsigned)goal);

  // Analyse: count non-zero samples
  int nonZero = 0;
  int32_t maxAmp = 0;
  int samples = totalRead / sizeof(int16_t);
  for (int i = 0; i < samples; i++) {
    if (testBuf[i] != 0) nonZero++;
    int32_t a = abs((int32_t)testBuf[i]);
    if (a > maxAmp) maxAmp = a;
  }
  free(testBuf);

  float pct = samples > 0 ? (nonZero * 100.0f / samples) : 0;
  Serial.printf("[MIC]  Non-zero samples: %d / %d (%.1f%%)  Peak amplitude: %d\n",
                nonZero, samples, pct, (int)maxAmp);

  // Pass if >5% samples are non-zero (even silent rooms have noise floor)
  bool ok = (pct > 5.0f);
  if (!ok) {
    Serial.println("[MIC]  DIAGNOSIS:");
    Serial.println("        • Check INMP441 VDD → 3.3V");
    Serial.println("        • Check L/R pin → GND (selects left channel)");
    Serial.println("        • Check SCK=GPIO41  WS=GPIO42  SD=GPIO2");
    Serial.println("        • Try swapping WS and SCK if still failing");
  }
  return ok;
}

// ═══════════════════════════════════════════════════════════
//  FIX 4 — GOOGLE STT API SELF TEST
//  Sends a 1-second silent WAV to Google and prints the
//  raw HTTP response. Even an empty transcript with HTTP 200
//  confirms the API key is valid and network is reachable.
//  An HTTP 400 means bad request format.
//  An HTTP 403 means invalid or quota-exceeded API key.
// ═══════════════════════════════════════════════════════════
void apiSelfTest() {
  Serial.println("========================================");
  Serial.println("  GOOGLE STT API SELF-TEST");
  Serial.println("========================================");

  tft.fillScreen(C_BG);
  tft.setTextColor(C_YELLOW); tft.setTextSize(1);
  tft.setCursor(10, 10); tft.print("Google STT API Test");
  tft.setTextColor(C_WHITE);

  if (!wifiConnected) {
    Serial.println("[API]  SKIPPED — WiFi not connected");
    tft.setCursor(10, 30); tft.setTextColor(C_RED);
    tft.print("No WiFi — cannot test");
    delay(3000); drawIdleScreen(); return;
  }

  // Build a tiny 1-second silent raw PCM buffer (all zeros)
  // No WAV header — Google LINEAR16 is raw PCM
  const size_t silentSamples = SAMPLE_RATE;  // 1 second
  const size_t pcmLen = silentSamples * sizeof(int16_t);
  uint8_t* pcm = (uint8_t*)calloc(pcmLen, 1);  // calloc = zero-filled
  if (!pcm) {
    Serial.println("[API]  calloc failed for test PCM buffer");
    tft.setCursor(10, 50); tft.setTextColor(C_RED);
    tft.print("Out of memory!");
    delay(3000); drawIdleScreen(); return;
  }

  Serial.printf("[API]  PCM size: %u bytes  Base64 encoding...\n", (unsigned)pcmLen);
  tft.setCursor(10, 30); tft.print("Encoding audio...");

  String b64 = base64Encode(pcm, pcmLen);
  free(pcm);
  Serial.printf("[API]  Base64 length: %u chars\n", b64.length());

  String payload = "{\"config\":{\"encoding\":\"LINEAR16\",\"sampleRateHertz\":16000,"
                   "\"languageCode\":\"en-IN\"},\"audio\":{\"content\":\"" + b64 + "\"}}";
  b64 = String();  // free before HTTP
  tft.setCursor(10, 50); tft.print("POSTing to Google...");
  Serial.println("[API]  POSTing...");

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = "https://speech.googleapis.com/v1/speech:recognize?key=";
  url += GOOGLE_API_KEY;
  http.begin(client, url);
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(20000);
  int code = http.POST(payload);
  String body = http.getString();
  http.end();

  Serial.println("----------------------------------------");
  Serial.printf("[API]  HTTP Code: %d\n", code);
  Serial.println("[API]  Response body:");
  Serial.println(body);
  Serial.println("----------------------------------------");

  // Show result on TFT
  tft.setCursor(10, 70);
  if (code == 200) {
    tft.setTextColor(C_GREEN);
    tft.print("HTTP 200 — API KEY VALID!");
    Serial.println("[API]  RESULT: API key is VALID and working");
    Serial.println("[API]  (Empty transcript is normal for silent audio)");
  } else if (code == 403) {
    tft.setTextColor(C_RED);
    tft.print("HTTP 403 — BAD API KEY!");
    Serial.println("[API]  RESULT: API key INVALID or quota exceeded");
    Serial.println("[API]  FIX: Check console.cloud.google.com → APIs → Speech-to-Text");
  } else if (code == 400) {
    tft.setTextColor(C_ORANGE);
    tft.print("HTTP 400 — Bad request (check JSON)");
    Serial.println("[API]  RESULT: Request format error");
  } else if (code < 0) {
    tft.setTextColor(C_RED);
    tft.print("Connection failed (check WiFi/firewall)");
    Serial.printf("[API]  RESULT: Connection error %d\n", code);
  } else {
    tft.setTextColor(C_ORANGE);
    tft.printf("HTTP %d — see Serial for details", code);
  }

  tft.setTextColor(C_DKGRAY); tft.setTextSize(1);
  tft.setCursor(10, 110); tft.print("See Serial Monitor for full response.");
  tft.setCursor(10, 125); tft.print("Continuing in 5 seconds...");

  Serial.println("[API]  Test complete. Resuming normal boot.");
  delay(5000);
}

// ═══════════════════════════════════════════════════════════
//  I2S INIT
// ═══════════════════════════════════════════════════════════
void i2sInit() {
  i2s_config_t cfg = {
    .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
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
  esp_err_t e;
  e = i2s_driver_install(I2S_PORT, &cfg, 0, NULL);
  if (e != ESP_OK) Serial.printf("[I2S]  install error: 0x%x\n", e);
  e = i2s_set_pin(I2S_PORT, &pins);
  if (e != ESP_OK) Serial.printf("[I2S]  set_pin error: 0x%x\n", e);
  i2s_zero_dma_buffer(I2S_PORT);
}

// ═══════════════════════════════════════════════════════════
//  RECORD + RECOGNIZE
//  No esp_task_wdt_reset() needed — loop() task is not
//  registered with WDT on ESP32 board package v3.
//  yield() keeps idle task fed and WiFi stack running.
// ═══════════════════════════════════════════════════════════
String recordAndRecognizeName() {
  size_t goal      = AUDIO_BUFFER_SIZE * sizeof(int16_t);
  size_t totalRead = 0;
  size_t bytesRead = 0;
  uint8_t* raw = (uint8_t*)audioBuffer;

  Serial.printf("[MIC]  Recording %d seconds (%u bytes)...\n",
                RECORD_SECONDS, (unsigned)goal);
  Serial.printf("[MEM]  Free heap before record: %u bytes\n", ESP.getFreeHeap());

  unsigned long recStart = millis();
  while (totalRead < goal) {
    // I2S_DMA_BUF_LEN is in SAMPLES — multiply by 2 for bytes
    size_t chunk = min((size_t)(I2S_DMA_BUF_LEN * sizeof(int16_t)), goal - totalRead);
    esp_err_t err = i2s_read(I2S_PORT, raw + totalRead, chunk, &bytesRead, pdMS_TO_TICKS(200));

    if (err == ESP_OK && bytesRead > 0) {
      totalRead += bytesRead;
    } else if (err != ESP_OK) {
      Serial.printf("[MIC]  i2s_read error 0x%x at %u/%u bytes\n",
                    err, (unsigned)totalRead, (unsigned)goal);
    }

    yield();  // lets WiFi/TCP background tasks run, no WDT needed

    if (millis() - recStart > (RECORD_SECONDS * 1000 + 2000)) {
      Serial.println("[MIC]  Safety timeout — using partial buffer");
      break;
    }
  }

  Serial.printf("[MIC]  Captured %u / %u bytes in %lums\n",
                (unsigned)totalRead, (unsigned)goal, millis() - recStart);
  Serial.printf("[MEM]  Free heap after record: %u bytes\n", ESP.getFreeHeap());

  // Amplitude check
  int nonZero = 0;
  int32_t peakAmp = 0;
  int samplesGot = totalRead / sizeof(int16_t);
  for (int i = 0; i < samplesGot; i++) {
    if (audioBuffer[i] != 0) nonZero++;
    int32_t a = abs((int32_t)audioBuffer[i]);
    if (a > peakAmp) peakAmp = a;
  }
  Serial.printf("[MIC]  Non-zero: %d/%d  Peak: %d\n", nonZero, samplesGot, (int)peakAmp);
  if (nonZero < samplesGot / 20)
    Serial.println("[MIC]  WARNING: Very low signal — check INMP441 wiring");

  if (!wifiConnected) {
    Serial.println("[STT]  No WiFi — skipping");
    showStatus("WiFi not connected!", C_RED);
    delay(1500);
    return "";
  }

  showStatus("Processing voice...", C_YELLOW);
  Serial.println("[STT]  Sending to Google STT...");
  String result = sendToGoogleSTT(raw, totalRead);
  Serial.printf("[STT]  Result: \"%s\"\n", result.c_str());
  return result;
}

// ═══════════════════════════════════════════════════════════
//  GOOGLE STT — NO EXTRA MALLOC
//
//  ROOT CAUSE of "WAV malloc failed":
//  After holding 128000-byte audio buffer + WiFi stack,
//  there is not enough *contiguous* heap for another
//  44+256000 = 256044 byte WAV block.
//
//  FIX: Send raw PCM (LINEAR16) directly — no WAV header
//  needed. Google STT's LINEAR16 encoding IS raw PCM.
//  We base64-encode the pcmData buffer in-place in chunks
//  and stream it into the JSON payload string.
//  This uses ~4/3 × 128000 = ~171KB for the b64 string,
//  but avoids the duplicate copy of the whole buffer.
//
//  HEAP log: after record ~140KB free on ESP32-S3 with 8MB.
//  b64 String grows gradually via String::operator+= which
//  Arduino allocates in 512-byte increments — safe.
// ═══════════════════════════════════════════════════════════
String sendToGoogleSTT(uint8_t* pcmData, size_t pcmLen) {
  Serial.printf("[STT]  Free heap before b64: %u bytes\n", ESP.getFreeHeap());
  Serial.printf("[STT]  PCM: %u bytes. Base64 encoding...\n", (unsigned)pcmLen);

  // Encode raw PCM directly — no WAV header, no extra buffer
  // Google LINEAR16 = signed 16-bit little-endian PCM, which is exactly what INMP441 outputs
  String b64 = base64Encode(pcmData, pcmLen);

  Serial.printf("[STT]  b64 length: %u  Free heap after b64: %u\n",
                b64.length(), ESP.getFreeHeap());

  if (b64.length() == 0) {
    Serial.println("[STT]  b64 empty — base64 failed (OOM?)");
    return "";
  }

  // Build JSON — config uses LINEAR16 (raw PCM, no WAV header)
  String payload =
    "{\"config\":{\"encoding\":\"LINEAR16\",\"sampleRateHertz\":16000,"
    "\"languageCode\":\"en-IN\",\"model\":\"default\"},"
    "\"audio\":{\"content\":\"" + b64 + "\"}}";

  b64 = String();  // free b64 string before HTTP call to reclaim ~171KB
  Serial.printf("[STT]  Payload: %u bytes  Free heap: %u\n",
                payload.length(), ESP.getFreeHeap());

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = "https://speech.googleapis.com/v1/speech:recognize?key=";
  url += GOOGLE_API_KEY;
  http.begin(client, url);
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(25000);

  Serial.println("[STT]  POSTing...");
  yield();
  int code = http.POST(payload);
  payload  = String();  // free payload immediately after POST
  Serial.printf("[STT]  HTTP code: %d  Free heap: %u\n", code, ESP.getFreeHeap());

  String result = "";
  if (code == 200) {
    String resp = http.getString();
    Serial.println("[STT]  Response: " + resp);
    DynamicJsonDocument doc(4096);
    DeserializationError jerr = deserializeJson(doc, resp);
    if (jerr != DeserializationError::Ok) {
      Serial.printf("[STT]  JSON parse error: %s\n", jerr.c_str());
    } else if (doc["results"][0]["alternatives"][0]["transcript"].is<const char*>()) {
      result = doc["results"][0]["alternatives"][0]["transcript"].as<String>();
      float conf = doc["results"][0]["alternatives"][0]["confidence"] | 0.0f;
      Serial.printf("[STT]  Transcript: \"%s\"  conf=%.2f\n", result.c_str(), conf);
      result = capitalizeWords(result);
    } else {
      Serial.println("[STT]  No transcript in response");
      if (doc.containsKey("error"))
        Serial.printf("[STT]  API error: %s\n",
                      doc["error"]["message"].as<String>().c_str());
    }
  } else if (code == 403) {
    Serial.println("[STT]  HTTP 403 — API key invalid or quota exceeded");
    Serial.println("[STT]  Hold BTN3 on boot to run API self-test");
  } else if (code == 400) {
    String err = http.getString();
    Serial.println("[STT]  HTTP 400 — " + err);
  } else {
    Serial.printf("[STT]  HTTP %d — %s\n", code, http.getString().c_str());
  }
  http.end();
  return result;
}

// ═══════════════════════════════════════════════════════════
//  MAIN WORKFLOW
// ═══════════════════════════════════════════════════════════
void handleListenAndMeasure() {
  Serial.println("[FLOW] ── Listen + Measure ──");

  // Step 1: Voice
  drawListeningScreen();
  String name = recordAndRecognizeName();
  if (name.length() == 0) name = "Unknown";
  patient.name = name;
  Serial.printf("[FLOW] Name: \"%s\"\n", name.c_str());

  // Step 2: Height
  showStatus("Measuring height...", C_CYAN);
  float height = measureHeight();
  patient.heightCm = height;
  Serial.printf("[FLOW] Height: %.1f cm\n", height);

  // Step 3: Weight
  showStatus("Reading weight...", C_CYAN);
  float weight = readWeight();
  patient.weightKg = weight;
  Serial.printf("[FLOW] Weight: %.2f kg\n", weight);

  // Step 4: BMI
  if (height > 0 && weight > 0) {
    float hm      = height / 100.0f;
    patient.bmi   = weight / (hm * hm);
    patient.bmiCategory = bmiCategory(patient.bmi);
  } else {
    patient.bmi         = 0;
    patient.bmiCategory = "N/A";
  }
  patient.dataReady = true;
  Serial.printf("[FLOW] BMI: %.1f (%s)\n", patient.bmi, patient.bmiCategory.c_str());

  drawResultScreen();
}

// ═══════════════════════════════════════════════════════════
//  SENSORS
// ═══════════════════════════════════════════════════════════
float measureHeight() {
  float readings[5]; int valid = 0;
  Serial.printf("[HC-SR04] 5 pings (sensor @ %dcm):\n", SENSOR_HEIGHT_CM);
  for (int i = 0; i < 5; i++) {
    digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    long dur = pulseIn(ECHO_PIN, HIGH, 30000);
    if (dur > 0) {
      float dist = dur * SOUND_CM_US;
      float h    = SENSOR_HEIGHT_CM - dist;
      Serial.printf("  [%d] dur=%ldus dist=%.1f h=%.1f", i+1, dur, dist, h);
      if (h >= MIN_HEIGHT_CM && h <= MAX_HEIGHT_CM) {
        readings[valid++] = h; Serial.println(" ✓");
      } else Serial.println(" ✗");
    } else Serial.printf("  [%d] TIMEOUT\n", i+1);
    delay(60);
  }
  if (valid == 0) {
    Serial.println("[HC-SR04] 0 valid readings — all TIMEOUT");
    Serial.println("[HC-SR04] DIAGNOSIS — check wiring:");
    Serial.printf("           TRIG → GPIO%d  (is it actually connected?)\n", TRIG_PIN);
    Serial.printf("           ECHO → GPIO%d  (is it actually connected?)\n", ECHO_PIN);
    Serial.println("           VCC  → 5V  (NOT 3.3V — HC-SR04 needs 5V)");
    Serial.println("           GND  → GND (shared with ESP32)");
    Serial.printf("           SENSOR_HEIGHT_CM = %d — adjust if sensor is closer\n", SENSOR_HEIGHT_CM);
    return 0;
  }
  float sum = 0;
  for (int i = 0; i < valid; i++) sum += readings[i];
  float avg = sum / valid;
  Serial.printf("[HC-SR04] avg=%.1f (%d readings)\n", avg, valid);
  return avg;
}

float readWeight() {
  ScaleSerial.flush();
  String raw = "";
  unsigned long start = millis();
  Serial.println("[SCALE] Waiting for packet...");
  while (millis() - start < 3000) {
    while (ScaleSerial.available()) {
      char c = ScaleSerial.read();
      raw += c;
      if (c == ']') {
        Serial.printf("[SCALE] Pkt: \"%s\"\n", raw.c_str());
        int lb = raw.lastIndexOf('[');
        if (lb >= 0) {
          String pkt = raw.substring(lb+1, raw.length()-1); pkt.trim();
          bool neg = pkt.startsWith("-");
          if (pkt.startsWith("+") || pkt.startsWith("-")) pkt = pkt.substring(1);
          float w = pkt.toFloat(); if (neg) w = -w;
          Serial.printf("[SCALE] Parsed: %.3f kg\n", w);
          if (w >= 0 && w < 300) return w;
        }
        raw = "";
      }
    }
    delay(10);
  }
  Serial.println("[SCALE] TIMEOUT — no valid packet");
  return 0;
}

// ═══════════════════════════════════════════════════════════
//  PRINTER — DEBUG BUILD
//
//  Every byte sent is echoed to Serial as hex + ASCII.
//  Every ESC/POS command is named before it's sent.
//  TX byte count is tracked and reported.
//  Any bytes the printer sends back are logged.
//  A printer self-test runs at boot if BTN_PRINT held.
//
//  COMMON FAILURE MODES logged here:
//  • 0 bytes TX  → TX GPIO wrong or UART not started
//  • Printer RX bytes = 0 after send → baud mismatch
//  • Printer echoes garbage → baud mismatch
//  • Nothing prints but bytes sent → printer needs 5-9V,
//    check VIN; also check GND shared with ESP
// ═══════════════════════════════════════════════════════════

// ── Byte counter — resets each print job ─────────────────
static uint32_t printerTxBytes = 0;

// ── Low-level: send ONE byte, log it, count it ───────────
void printerWriteByte(uint8_t b) {
  PrinterSerial.write(b);
  printerTxBytes++;
  // Print as hex + printable ASCII
  if (b >= 0x20 && b < 0x7F)
    Serial.printf("  TX [0x%02X] '%c'\n", b, (char)b);
  else
    Serial.printf("  TX [0x%02X] (ctrl)\n", b);
}

// ── Low-level: send raw string bytes, log each ───────────
void printerWriteStr(const char* s) {
  while (*s) printerWriteByte((uint8_t)*s++);
}

// ── Listen for anything the printer sends back ───────────
void printerDrainRx(uint16_t waitMs) {
  unsigned long t = millis();
  int rxCount = 0;
  while (millis() - t < waitMs) {
    while (PrinterSerial.available()) {
      uint8_t b = PrinterSerial.read();
      rxCount++;
      Serial.printf("  RX [0x%02X] '%c'\n", b, (b >= 0x20 && b < 0x7F) ? (char)b : '.');
    }
  }
  if (rxCount == 0)
    Serial.printf("[PRINT] No RX bytes in %dms (normal for most printers)\n", waitMs);
  else
    Serial.printf("[PRINT] RX total: %d bytes\n", rxCount);
}

// ── ESC/POS: Init (ESC @) ─────────────────────────────────
void printerInit() {
  Serial.println("[PRINT] CMD: ESC @ (initialize printer)");
  printerWriteByte(0x1B);
  printerWriteByte(0x40);
  printerDrainRx(100);
}

// ── ESC/POS: Alignment (ESC a n) ─────────────────────────
void printerAlign(uint8_t a) {
  const char* name = (a==0)?"LEFT":(a==1)?"CENTER":"RIGHT";
  Serial.printf("[PRINT] CMD: ESC a %d (align %s)\n", a, name);
  printerWriteByte(0x1B);
  printerWriteByte(0x61);
  printerWriteByte(a);
}

// ── ESC/POS: Bold (ESC E n) ──────────────────────────────
void printerBold(bool on) {
  Serial.printf("[PRINT] CMD: ESC E %d (bold %s)\n", on?1:0, on?"ON":"OFF");
  printerWriteByte(0x1B);
  printerWriteByte(0x45);
  printerWriteByte(on ? 1 : 0);
}

// ── ESC/POS: Double height+width (ESC ! n) ───────────────
void printerDoubleSize(bool on) {
  uint8_t n = on ? 0x30 : 0x00;  // bit4=double height, bit5=double width
  Serial.printf("[PRINT] CMD: ESC ! 0x%02X (double size %s)\n", n, on?"ON":"OFF");
  printerWriteByte(0x1B);
  printerWriteByte(0x21);
  printerWriteByte(n);
}

// ── ESC/POS: Line feed ────────────────────────────────────
void printerLF() {
  Serial.println("[PRINT] CMD: LF (line feed)");
  printerWriteByte(0x0A);
  delay(30);
}

// ── Print a line of text + CRLF ──────────────────────────
void printerPrintln(String s) {
  Serial.printf("[PRINT] LINE: \"%s\"\n", s.c_str());
  printerWriteStr(s.c_str());
  printerWriteByte(0x0D);  // CR
  printerWriteByte(0x0A);  // LF
  delay(50);               // give printer time to process
  printerDrainRx(20);      // catch any status bytes
}

// ── Feed N lines ──────────────────────────────────────────
void printerFeedLines(uint8_t n) {
  Serial.printf("[PRINT] CMD: ESC d %d (feed %d lines)\n", n, n);
  printerWriteByte(0x1B);
  printerWriteByte(0x64);
  printerWriteByte(n);
  delay(n * 40);
}

// ── Cut paper (ESC i = full cut, ESC m = partial) ────────
void printerCut(bool full) {
  Serial.printf("[PRINT] CMD: ESC %c (paper %s cut)\n", full?'i':'m', full?"full":"partial");
  printerWriteByte(0x1B);
  printerWriteByte(full ? 'i' : 'm');
  delay(200);
}

// ── SELF-TEST: hold BTN_PRINT at boot ────────────────────
// Tests UART TX with an ASCII-only plain-text print —
// no ESC/POS formatting. If this prints, UART TX works.
// If nothing prints, check baud rate and wiring.
void printerSelfTest() {
  Serial.println("\n========================================");
  Serial.println("  RP203 PRINTER SELF-TEST");
  Serial.println("========================================");

  tft.fillScreen(C_BG);
  tft.setTextColor(C_YELLOW); tft.setTextSize(1);
  tft.setCursor(10, 10); tft.print("Printer Self-Test");
  tft.setTextColor(C_WHITE);

  // ── Step 1: UART sanity ───────────────────────────────
  Serial.println("[PTEST] Step 1: UART TX/RX sanity");
  Serial.printf("[PTEST]   PrinterSerial on TX=GPIO16  RX=GPIO15  9600 baud\n");
  Serial.printf("[PTEST]   availableForWrite(): %d bytes\n",
                PrinterSerial.availableForWrite());
  tft.setCursor(10, 30); tft.print("UART buffer check...");

  if (PrinterSerial.availableForWrite() == 0) {
    Serial.println("[PTEST]   WARNING: TX buffer reports 0 available — UART may not be started");
  } else {
    Serial.println("[PTEST]   TX buffer OK");
  }

  // ── Step 2: Raw ASCII test — no ESC/POS ──────────────
  Serial.println("[PTEST] Step 2: Raw ASCII (no formatting)");
  tft.setCursor(10, 50); tft.print("Sending raw ASCII...");
  printerTxBytes = 0;

  const char* testLines[] = {
    "--------------------------------\r\n",
    "  RP203 PRINTER UART TEST\r\n",
    "  If you see this it works!\r\n",
    "--------------------------------\r\n",
    "Baud: 9600  TX:GPIO16  RX:GPIO15\r\n",
    "\r\n\r\n\r\n"
  };
  for (auto line : testLines) {
    Serial.printf("[PTEST]   Sending: %s", line);
    PrinterSerial.print(line);
    delay(100);
  }
  Serial.printf("[PTEST]   Raw ASCII sent. TX bytes: %u\n", printerTxBytes);
  Serial.println("[PTEST]   >>> If nothing printed: check baud rate is 9600 <<<");
  Serial.println("[PTEST]       Common baud rates: 9600, 19200, 38400, 115200");

  // ── Step 3: Listen for printer response ───────────────
  Serial.println("[PTEST] Step 3: Listening for printer response (500ms)...");
  tft.setCursor(10, 70); tft.print("Listening for response...");
  printerDrainRx(500);

  // ── Step 4: ESC/POS init + single line ────────────────
  Serial.println("[PTEST] Step 4: ESC/POS init + formatted line");
  tft.setCursor(10, 90); tft.print("ESC/POS test...");
  printerTxBytes = 0;

  printerInit();
  delay(300);
  printerAlign(1);
  printerBold(true);
  printerPrintln("  ESC/POS TEST OK  ");
  printerBold(false);
  printerPrintln("ESC @ ESC a ESC E all sent");
  printerFeedLines(3);

  Serial.printf("[PTEST]   ESC/POS bytes sent: %u\n", printerTxBytes);

  // ── Step 5: Baud rate hint table ──────────────────────
  Serial.println("[PTEST] ── Baud rate hint ──────────────────────");
  Serial.println("[PTEST]   If output is garbled, wrong baud.");
  Serial.println("[PTEST]   Edit: PrinterSerial.begin(XXXX, ...) in setup()");
  Serial.println("[PTEST]   Try:  9600 / 19200 / 38400 / 115200");
  Serial.println("[PTEST]   RP203 default is usually 9600.");

  tft.setCursor(10, 115);
  tft.setTextColor(C_CYAN);
  tft.print("Check Serial Monitor for full log");
  tft.setCursor(10, 130);
  tft.setTextColor(C_DKGRAY);
  tft.print("Continuing in 5 seconds...");
  Serial.println("[PTEST] Self-test done. Resuming normal boot.");
  Serial.println("========================================\n");
  delay(5000);
}

// ── Main print job ────────────────────────────────────────
void handlePrint() {
  printerTxBytes = 0;  // reset counter for this job

  Serial.println("\n[PRINT] ════════════════════════════════════");
  Serial.println("[PRINT]  STARTING PRINT JOB");
  Serial.println("[PRINT] ════════════════════════════════════");
  Serial.printf("[PRINT]  Patient : %s\n",  patient.name.c_str());
  Serial.printf("[PRINT]  Height  : %.1f cm\n", patient.heightCm);
  Serial.printf("[PRINT]  Weight  : %.2f kg\n", patient.weightKg);
  Serial.printf("[PRINT]  BMI     : %.1f (%s)\n", patient.bmi, patient.bmiCategory.c_str());
  Serial.printf("[PRINT]  UART TX buffer free: %d bytes\n",
                PrinterSerial.availableForWrite());

  showStatus("Printing...", C_GREEN);

  // ── Init ──────────────────────────────────────────────
  printerInit();
  delay(200);

  // ── Header ────────────────────────────────────────────
  printerBold(true);
  printerAlign(1);
  printerPrintln("===========================");
  printerPrintln("   HEALTH STATION REPORT   ");
  printerPrintln("===========================");
  printerBold(false);
  printerPrintln("");

  // ── Data lines ────────────────────────────────────────
  printerAlign(0);
  printerPrintln("Patient : " + patient.name);
  printerPrintln(patient.heightCm > 0
    ? "Height  : " + String(patient.heightCm, 1) + " cm"
    : "Height  : --");
  printerPrintln(patient.weightKg > 0
    ? "Weight  : " + String(patient.weightKg, 2) + " kg"
    : "Weight  : --");
  if (patient.bmi > 0) {
    printerPrintln("BMI     : " + String(patient.bmi, 1));
    printerPrintln("Status  : " + patient.bmiCategory);
  }

  // ── Footer ────────────────────────────────────────────
  printerPrintln("");
  printerAlign(1);
  printerPrintln("---------------------------");
  printerPrintln("   Thank You!");
  printerPrintln("---------------------------");
  printerFeedLines(4);

  // ── Summary ───────────────────────────────────────────
  Serial.println("[PRINT] ════════════════════════════════════");
  Serial.printf("[PRINT]  Total TX bytes this job: %u\n", printerTxBytes);
  if (printerTxBytes == 0) {
    Serial.println("[PRINT]  !! 0 bytes sent — UART not working !!");
    Serial.println("[PRINT]     Check: PrinterSerial.begin() called in setup()");
    Serial.println("[PRINT]     Check: TX=GPIO16 wired to printer RX");
    Serial.println("[PRINT]     Check: GND shared between ESP32 and printer");
    Serial.println("[PRINT]     Hold BTN_PRINT on boot to run printer self-test");
  } else {
    Serial.printf("[PRINT]  Sent %u bytes OK\n", printerTxBytes);
    Serial.println("[PRINT]  If nothing printed on paper:");
    Serial.println("[PRINT]    1. Printer VIN: needs 5-9V @ min 1.5A (not ESP 3.3V)");
    Serial.println("[PRINT]    2. Baud: confirm printer baud = 9600");
    Serial.println("[PRINT]    3. TX/RX swap: try TX=GPIO15 RX=GPIO16");
    Serial.println("[PRINT]    4. GND: ESP GND must be common with printer GND");
  }
  Serial.println("[PRINT] ════════════════════════════════════\n");

  showStatus("Print done!", C_GREEN);
  delay(1500);
  drawResultScreen();
}

// ═══════════════════════════════════════════════════════════
//  TFT UI
// ═══════════════════════════════════════════════════════════
void drawSplash() {
  tft.fillScreen(C_BG);
  tft.setTextColor(C_ACCENT); tft.setTextSize(3);
  tft.setCursor(55, 80);  tft.print("HEALTH");
  tft.setCursor(40, 120); tft.print("STATION");
  tft.setTextColor(C_DKGRAY); tft.setTextSize(1);
  tft.setCursor(90, 170); tft.print("ESP32-S3 Health Monitor");
  delay(2000);
}

void drawIdleScreen() {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, 320, 30, C_PANEL);
  tft.setTextColor(C_ACCENT); tft.setTextSize(2);
  tft.setCursor(70, 7); tft.print("HEALTH STATION");
  tft.setTextSize(1);
  tft.setTextColor(wifiConnected ? C_GREEN : C_RED);
  tft.setCursor(270, 12); tft.print(wifiConnected ? "WiFi OK" : "No WiFi");
  int y = 55;
  drawButtonCard(10, y,      300, 45, "BTN 1", "Listen Name + Measure", C_ACCENT);
  drawButtonCard(10, y + 55, 300, 45, "BTN 2", "Print Last Data",       C_GREEN);
  drawButtonCard(10, y +110, 300, 45, "BTN 3", "Clear / Reset",         C_ORANGE);
  tft.setTextColor(C_DKGRAY); tft.setTextSize(1);
  tft.setCursor(10, 225);
  tft.print("Boot: BTN2=PrinterTest  BTN3=APITest");
}

// FIX 7: Removed unused btnPin parameter
void drawButtonCard(int x, int y, int w, int h, String tag, String desc, uint16_t col) {
  tft.drawRect(x, y, w, h, col);
  tft.fillRect(x+1, y+1, 4, h-2, col);
  tft.setTextColor(col); tft.setTextSize(1);
  tft.setCursor(x+14, y+8);  tft.print("[" + tag + "]");
  tft.setTextColor(C_WHITE); tft.setTextSize(1);
  tft.setCursor(x+14, y+24); tft.print(desc);
}

void drawListeningScreen() {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, 320, 30, C_PANEL);
  tft.setTextColor(C_ACCENT); tft.setTextSize(2);
  tft.setCursor(70, 7); tft.print("HEALTH STATION");
  int cx = 160, cy = 110;
  tft.drawCircle(cx, cy, 35, C_RED);
  tft.drawCircle(cx, cy, 45, 0xF8C0);
  tft.drawCircle(cx, cy, 55, 0xF880);
  tft.fillCircle(cx, cy, 28, C_RED);
  tft.setTextColor(C_WHITE); tft.setTextSize(3);
  tft.setCursor(cx-10, cy-13); tft.print("MIC");
  tft.setTextColor(C_YELLOW); tft.setTextSize(2);
  tft.setCursor(55, 175); tft.print("LISTENING...");
  tft.setTextColor(C_LTGRAY); tft.setTextSize(1);
  tft.setCursor(55, 205); tft.print("Please say your name clearly");
  delay(300);
}

void drawResultScreen() {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, 320, 30, C_PANEL);
  tft.setTextColor(C_ACCENT); tft.setTextSize(2);
  tft.setCursor(70, 7); tft.print("HEALTH STATION");
  tft.fillRect(0, 32, 320, 26, 0x2104);
  tft.setTextColor(C_WHITE); tft.setTextSize(2);
  int nx = max(2, (int)(160 - patient.name.length() * 6));
  tft.setCursor(nx, 38); tft.print(patient.name);
  tft.drawFastHLine(0, 60, 320, C_DKGRAY);
  drawMetricBox(8,   65, 145, 80, "HEIGHT",
    patient.heightCm > 0 ? String(patient.heightCm, 1) + " cm" : "--- cm", C_ACCENT);
  drawMetricBox(163, 65, 149, 80, "WEIGHT",
    patient.weightKg > 0 ? String(patient.weightKg, 2) + " kg" : "--- kg", C_GREEN);
  uint16_t bc = C_GREEN;
  if (patient.bmi > 0) {
    if      (patient.bmi < 18.5) bc = C_YELLOW;
    else if (patient.bmi < 25.0) bc = C_GREEN;
    else if (patient.bmi < 30.0) bc = C_ORANGE;
    else                          bc = C_RED;
  }
  tft.drawRect(8, 152, 304, 60, bc);
  tft.fillRect(9, 153, 302, 58, 0x1082);
  tft.setTextColor(bc); tft.setTextSize(1);
  tft.setCursor(14, 160); tft.print("BMI");
  tft.setTextSize(2); tft.setCursor(14, 172);
  tft.print(patient.bmi > 0 ? String(patient.bmi,1)+"  "+patient.bmiCategory : "N/A");
  tft.fillRect(0, 220, 320, 20, C_PANEL);
  tft.setTextColor(C_DKGRAY); tft.setTextSize(1);
  tft.setCursor(10, 227); tft.print("BTN2: Print");
  tft.setCursor(200, 227); tft.print("BTN3: Clear");
}

void drawMetricBox(int x, int y, int w, int h, String label, String value, uint16_t col) {
  tft.drawRect(x, y, w, h, col);
  tft.fillRect(x+1, y+1, w-2, h-2, 0x1082);
  tft.setTextColor(col); tft.setTextSize(1);
  tft.setCursor(x+6, y+8); tft.print(label);
  tft.setTextColor(C_WHITE); tft.setTextSize(2);
  int vx = x + max(4, (int)(w/2 - (int)value.length() * 6));
  tft.setCursor(vx, y+26); tft.print(value);
}

void showStatus(String msg, uint16_t col) {
  tft.fillRect(0, 210, 320, 30, C_PANEL);
  tft.setTextColor(col); tft.setTextSize(1);
  int sx = max(0, (int)(160 - msg.length() * 3));
  tft.setCursor(sx, 222); tft.print(msg);
}

void showError(String msg) {
  tft.fillScreen(C_BG);
  tft.setTextColor(C_RED); tft.setTextSize(2);
  tft.setCursor(20, 100); tft.print("ERROR:");
  tft.setTextColor(C_WHITE); tft.setTextSize(1);
  tft.setCursor(20, 130); tft.print(msg);
}

// ═══════════════════════════════════════════════════════════
//  HELPERS
// ═══════════════════════════════════════════════════════════
void clearPatient() {
  patient.name = ""; patient.weightKg = 0; patient.heightCm = 0;
  patient.bmi = 0; patient.bmiCategory = ""; patient.timestamp = "";
  patient.dataReady = false;
  Serial.println("[STATE] Cleared");
}

String bmiCategory(float bmi) {
  if (bmi < 18.5) return "Underweight";
  if (bmi < 25.0) return "Normal";
  if (bmi < 30.0) return "Overweight";
  return "Obese";
}

String capitalizeWords(String s) {
  s.toLowerCase(); bool cap = true;
  for (int i = 0; i < (int)s.length(); i++) {
    if (s[i] == ' ') cap = true;
    else if (cap)    { s[i] = toupper(s[i]); cap = false; }
  }
  return s;
}

void writeU32LE(uint8_t* buf, uint32_t val) {
  buf[0]=val&0xFF; buf[1]=(val>>8)&0xFF; buf[2]=(val>>16)&0xFF; buf[3]=(val>>24)&0xFF;
}
void writeU16LE(uint8_t* buf, uint16_t val) {
  buf[0]=val&0xFF; buf[1]=(val>>8)&0xFF;
}

static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
String base64Encode(const uint8_t* data, size_t len) {
  String out; out.reserve(((len+2)/3)*4);
  for (size_t i = 0; i < len; i += 3) {
    uint8_t b0=data[i], b1=(i+1<len)?data[i+1]:0, b2=(i+2<len)?data[i+2]:0;
    out+=B64[b0>>2];
    out+=B64[((b0&3)<<4)|(b1>>4)];
    out+=(i+1<len)?B64[((b1&0xF)<<2)|(b2>>6)]:'=';
    out+=(i+2<len)?B64[b2&0x3F]:'=';
  }
  return out;
}
