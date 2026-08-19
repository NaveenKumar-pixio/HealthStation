/*
 ============================================================
  HEALTH STATION — ESP32-S3  (Bug-Fixed Build)
  
  FIXES vs previous version:
  ─────────────────────────────────────────────────────────
  1. WDT CRASH FIX — i2s_read() loop now feeds the watchdog
     via esp_task_wdt_reset() each chunk so the 4-second
     blocking record does not reboot the device.
     
  2. BUFFER SIZE FIX — was malloc(AUDIO_BUFFER_SIZE) but
     AUDIO_BUFFER_SIZE is in SAMPLES not bytes.
     Correct: malloc(AUDIO_BUFFER_SIZE * sizeof(int16_t))
     The old code overflowed the heap and corrupted memory,
     causing random resets mid-recording.

  3. MIC SELF-TEST — on boot, records 1 second of silence
     and checks if I2S returned any non-zero samples.
     Result printed on TFT and Serial.

  4. GOOGLE STT API TEST — separate test mode (hold BTN_CLEAR
     on boot) sends a known short audio clip to Google API
     and prints HTTP code + raw JSON to Serial. Use this to
     verify your API key is valid before real use.

  5. AUDIO BUFFER GUARD — malloc failure now shows error on
     TFT and halts cleanly instead of crashing.

  6. STT TIMEOUT — HTTPClient timeout raised to 20s to avoid
     premature cut-off on slow networks.

  7. drawButtonCard() signature fix — removed unused btnPin
     parameter that was causing type mismatch warnings.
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
#include <esp_task_wdt.h>   // ← needed for WDT feed
#include <math.h>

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
#define SENSOR_HEIGHT_CM  200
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

  // ── FIX 4: API test if BTN_CLEAR held at boot ─────────────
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
    esp_task_wdt_reset();   // ← FIX 1: feed watchdog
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

  // Build a tiny 1-second silent WAV (all zeros)
  const size_t silentSamples = SAMPLE_RATE;  // 1 second
  const size_t pcmLen = silentSamples * sizeof(int16_t);
  const size_t wavLen = 44 + pcmLen;
  uint8_t* wav = (uint8_t*)calloc(wavLen, 1);  // calloc = zero-filled
  if (!wav) {
    Serial.println("[API]  calloc failed for test WAV");
    return;
  }

  // Fill WAV header
  memcpy(wav,    "RIFF", 4); writeU32LE(wav+4, wavLen - 8);
  memcpy(wav+8,  "WAVE", 4); memcpy(wav+12, "fmt ", 4);
  writeU32LE(wav+16, 16);    writeU16LE(wav+20, 1);   // PCM
  writeU16LE(wav+22, 1);                               // mono
  writeU32LE(wav+24, SAMPLE_RATE);
  writeU32LE(wav+28, SAMPLE_RATE * 2);                 // byteRate
  writeU16LE(wav+32, 2);                               // blockAlign
  writeU16LE(wav+34, 16);                              // bits
  memcpy(wav+36, "data", 4); writeU32LE(wav+40, pcmLen);
  // pcm data is already all zeros from calloc

  Serial.printf("[API]  WAV size: %u bytes  Base64 encoding...\n", (unsigned)wavLen);
  tft.setCursor(10, 30); tft.print("Encoding WAV...");

  String b64 = base64Encode(wav, wavLen);
  free(wav);
  Serial.printf("[API]  Base64 length: %u chars\n", b64.length());

  String payload = "{\"config\":{\"encoding\":\"LINEAR16\",\"sampleRateHertz\":16000,"
                   "\"languageCode\":\"en-IN\"},\"audio\":{\"content\":\"" + b64 + "\"}}";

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
//  FIX 1: Feed watchdog every chunk so 4-second loop
//         doesn't trigger the task WDT reboot.
// ═══════════════════════════════════════════════════════════
String recordAndRecognizeName() {
  size_t goal      = AUDIO_BUFFER_SIZE * sizeof(int16_t);
  size_t totalRead = 0;
  size_t bytesRead = 0;
  uint8_t* raw = (uint8_t*)audioBuffer;

  Serial.printf("[MIC]  Recording %d seconds (%u bytes)...\n",
                RECORD_SECONDS, (unsigned)goal);

  unsigned long recStart = millis();
  while (totalRead < goal) {
    // Read one DMA chunk at a time
    size_t chunk = min((size_t)(I2S_DMA_BUF_LEN * sizeof(int16_t)), goal - totalRead);
    esp_err_t err = i2s_read(I2S_PORT, raw + totalRead, chunk, &bytesRead, pdMS_TO_TICKS(200));

    if (err == ESP_OK && bytesRead > 0) {
      totalRead += bytesRead;
    } else if (err != ESP_OK) {
      Serial.printf("[MIC]  i2s_read error 0x%x at %u/%u bytes\n",
                    err, (unsigned)totalRead, (unsigned)goal);
    }

    // ── FIX 1: CRITICAL — feed watchdog every loop iteration ──
    esp_task_wdt_reset();
    yield();  // also lets background WiFi/TCP tasks run

    // Safety timeout (slightly more than RECORD_SECONDS)
    if (millis() - recStart > (RECORD_SECONDS * 1000 + 2000)) {
      Serial.println("[MIC]  Recording timeout — using partial buffer");
      break;
    }
  }

  Serial.printf("[MIC]  Captured %u / %u bytes in %lums\n",
                (unsigned)totalRead, (unsigned)goal, millis() - recStart);

  // Quick amplitude check after recording
  int nonZero = 0;
  int32_t peakAmp = 0;
  int samplesGot = totalRead / sizeof(int16_t);
  for (int i = 0; i < samplesGot; i++) {
    if (audioBuffer[i] != 0) nonZero++;
    int32_t a = abs((int32_t)audioBuffer[i]);
    if (a > peakAmp) peakAmp = a;
  }
  Serial.printf("[MIC]  Non-zero: %d/%d  Peak: %d\n", nonZero, samplesGot, (int)peakAmp);
  if (nonZero < samplesGot / 20) {
    Serial.println("[MIC]  WARNING: Very low signal — mic may not be connected correctly");
    Serial.println("[MIC]  Check: VDD=3.3V  L/R=GND  SCK=41  WS=42  SD=2");
  }

  if (!wifiConnected) {
    Serial.println("[STT]  No WiFi — skipping Google STT");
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
//  GOOGLE STT
// ═══════════════════════════════════════════════════════════
String sendToGoogleSTT(uint8_t* pcmData, size_t pcmLen) {
  size_t wavLen = 44 + pcmLen;
  uint8_t* wav  = (uint8_t*)malloc(wavLen);
  if (!wav) {
    Serial.println("[STT]  WAV malloc failed");
    return "";
  }

  // Build WAV header
  uint32_t sr  = SAMPLE_RATE;
  uint16_t ch  = 1, bits = 16;
  uint32_t byr = sr * ch * bits / 8;
  uint16_t bal = ch * bits / 8;
  memcpy(wav,    "RIFF", 4); writeU32LE(wav+4,  wavLen-8);
  memcpy(wav+8,  "WAVE", 4); memcpy(wav+12, "fmt ", 4);
  writeU32LE(wav+16, 16);    writeU16LE(wav+20, 1);
  writeU16LE(wav+22, ch);    writeU32LE(wav+24, sr);
  writeU32LE(wav+28, byr);   writeU16LE(wav+32, bal);
  writeU16LE(wav+34, bits);  memcpy(wav+36, "data", 4);
  writeU32LE(wav+40, pcmLen); memcpy(wav+44, pcmData, pcmLen);

  Serial.printf("[STT]  WAV: %u bytes. Encoding...\n", (unsigned)wavLen);
  esp_task_wdt_reset();  // base64 encoding takes time too
  String b64 = base64Encode(wav, wavLen);
  free(wav);
  Serial.printf("[STT]  b64 length: %u\n", b64.length());

  String payload =
    "{\"config\":{\"encoding\":\"LINEAR16\",\"sampleRateHertz\":16000,"
    "\"languageCode\":\"en-IN\"},\"audio\":{\"content\":\"" + b64 + "\"}}";

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = "https://speech.googleapis.com/v1/speech:recognize?key=";
  url += GOOGLE_API_KEY;
  http.begin(client, url);
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(20000);  // FIX 6: raised from 15s to 20s

  Serial.println("[STT]  POSTing...");
  esp_task_wdt_reset();
  int code = http.POST(payload);
  Serial.printf("[STT]  HTTP code: %d\n", code);

  String result = "";
  if (code == 200) {
    String resp = http.getString();
    Serial.print("[STT]  Response: "); Serial.println(resp);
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
      Serial.println("[STT]  No transcript — audio may be silent or unclear");
      if (doc.containsKey("error")) {
        Serial.printf("[STT]  API error: %s\n",
                      doc["error"]["message"].as<String>().c_str());
      }
    }
  } else if (code == 403) {
    Serial.println("[STT]  HTTP 403 — API key invalid or quota exceeded");
    Serial.println("[STT]  Boot with BTN_CLEAR held to run API self-test");
  } else {
    Serial.printf("[STT]  Error %d: %s\n", code, http.getString().c_str());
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
  if (valid == 0) { Serial.println("[HC-SR04] 0 valid"); return 0; }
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
//  PRINTER
// ═══════════════════════════════════════════════════════════
void handlePrint() {
  Serial.printf("[PRINT] %s  H=%.1f  W=%.2f  BMI=%.1f (%s)\n",
                patient.name.c_str(), patient.heightCm, patient.weightKg,
                patient.bmi, patient.bmiCategory.c_str());
  showStatus("Printing...", C_GREEN);
  printerInit(); delay(200);
  printerBold(true); printerAlign(1);
  printerPrintln("===========================");
  printerPrintln("   HEALTH STATION REPORT   ");
  printerPrintln("===========================");
  printerBold(false); printerPrintln("");
  printerAlign(0);
  printerPrintln("Patient : " + patient.name);
  printerPrintln(patient.heightCm > 0
    ? "Height  : " + String(patient.heightCm, 1) + " cm" : "Height  : --");
  printerPrintln(patient.weightKg > 0
    ? "Weight  : " + String(patient.weightKg, 2) + " kg" : "Weight  : --");
  if (patient.bmi > 0) {
    printerPrintln("BMI     : " + String(patient.bmi, 1));
    printerPrintln("Status  : " + patient.bmiCategory);
  }
  printerPrintln(""); printerAlign(1);
  printerPrintln("---------------------------");
  printerPrintln("   Thank You!");
  printerPrintln("---------------------------");
  printerPrintln(""); printerPrintln(""); printerPrintln("");
  Serial.println("[PRINT] Done");
  showStatus("Print done!", C_GREEN);
  delay(1500); drawResultScreen();
}
void printerInit()           { PrinterSerial.write(0x1B); PrinterSerial.write(0x40); }
void printerAlign(uint8_t a) { PrinterSerial.write(0x1B); PrinterSerial.write(0x61); PrinterSerial.write(a); }
void printerBold(bool on)    { PrinterSerial.write(0x1B); PrinterSerial.write(0x45); PrinterSerial.write(on?1:0); }
void printerPrintln(String s){ PrinterSerial.println(s); delay(50); }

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
  tft.setCursor(40, 225);
  tft.print("Hold BTN3 on boot = API test");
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
