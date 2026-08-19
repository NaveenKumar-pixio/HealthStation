/*
 ============================================================
  HEALTH STATION — ESP32-S3
  Hardware: ILI9341 TFT | HC-SR04 | UART Weighing Scale
            INMP441 I2S Mic | RP203 Thermal Printer | 3 Buttons
  Features: Voice Name Capture (Google STT via WiFi)
            Height Measurement | Weight Reading | Thermal Print
 ============================================================

 ── PINOUT SUMMARY ──────────────────────────────────────────

  ILI9341 TFT (SPI)
    MOSI  → GPIO 11
    MISO  → GPIO 13
    SCLK  → GPIO 12
    CS    → GPIO 10
    DC    → GPIO 9
    RST   → GPIO 8
    BL    → 3.3V (or GPIO for PWM dimming)

  HC-SR04 Ultrasonic (Height)
    TRIG  → GPIO 4
    ECHO  → GPIO 5

  UART Weighing Scale
    TX(Scale) → GPIO 18  (ESP32 RX)
    RX(Scale) → GPIO 17  (ESP32 TX — usually unused)
    Baud      → 9600

  INMP441 I2S Microphone
    SCK   → GPIO 41
    WS    → GPIO 42
    SD    → GPIO 2
    L/R   → GND  (Left channel)
    VDD   → 3.3V
    GND   → GND

  RP203 Thermal Printer (UART)
    TX(ESP) → GPIO 16  (→ Printer RX)
    RX(ESP) → GPIO 15  (← Printer TX)
    Baud    → 9600
    VIN     → 5–9V external supply (do NOT power from ESP 3.3V)
    GND     → Common GND with ESP

  Buttons (Active LOW, internal pull-up)
    BTN_LISTEN  → GPIO 6   (Listen for name + measure)
    BTN_PRINT   → GPIO 7   (Print data)
    BTN_CLEAR   → GPIO 21  (Clear / Reset)

 ── LIBRARIES NEEDED ────────────────────────────────────────
  Adafruit ILI9341     → Library Manager
  Adafruit GFX         → Library Manager
  ArduinoJson          → Library Manager (v6)
  driver/i2s.h         → Built-in ESP-IDF (no install needed)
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

// ─── WiFi Credentials ────────────────────────────────────
#define WIFI_SSID     "SWM"
#define WIFI_PASSWORD "12345678"

// ─── Google Speech-to-Text API Key ───────────────────────
// Get free key at: https://console.cloud.google.com/
#define GOOGLE_API_KEY "YOUR_GOOGLE_STT_API_KEY"

// ─── TFT Pins ─────────────────────────────────────────────
#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8
#define TFT_MOSI 11
#define TFT_MISO 13
#define TFT_CLK  12

// ─── HC-SR04 Pins ─────────────────────────────────────────
#define TRIG_PIN  4
#define ECHO_PIN  5

// ─── Button Pins ──────────────────────────────────────────
#define BTN_LISTEN 6
#define BTN_PRINT  7
#define BTN_CLEAR  21

// ─── INMP441 I2S Pins ─────────────────────────────────────
#define I2S_SCK   41
#define I2S_WS    42
#define I2S_SD     2
#define I2S_PORT  I2S_NUM_0

// ─── UART Serials ─────────────────────────────────────────
// Scale  → Serial1 (RX=18, TX=17)
// Printer→ Serial2 (TX=16, RX=15)
HardwareSerial ScaleSerial(1);
HardwareSerial PrinterSerial(2);

// ─── Sensor / Measurement Constants ──────────────────────
#define SENSOR_HEIGHT_CM   200  // Height from floor to ultrasonic sensor
#define MAX_HEIGHT_CM      220
#define MIN_HEIGHT_CM       50
#define SOUND_CM_US        0.01715f  // 1/(2 * 58.2)

// ─── I2S Audio Config ─────────────────────────────────────
#define SAMPLE_RATE        16000
#define SAMPLE_BITS        16
#define RECORD_SECONDS     4
#define I2S_DMA_BUF_COUNT  8
#define I2S_DMA_BUF_LEN    1024
#define AUDIO_BUFFER_SIZE  (SAMPLE_RATE * RECORD_SECONDS * 2)  // 16-bit = 2 bytes

// ─── Colors ───────────────────────────────────────────────
#define C_BG        0x0841   // Near-black dark blue
#define C_PANEL     0x1082   // Dark panel
#define C_ACCENT    0x07FF   // Cyan
#define C_GREEN     0x07E0
#define C_CYAN      0x07FF
#define C_YELLOW    0xFFE0
#define C_RED       0xF800
#define C_WHITE     0xFFFF
#define C_LTGRAY    0xC618
#define C_DKGRAY    0x4208
#define C_ORANGE    0xFC60

// ─── TFT Object ───────────────────────────────────────────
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
int16_t* audioBuffer = nullptr;
bool wifiConnected = false;

// ═══════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);

  // Button pins
  pinMode(BTN_LISTEN, INPUT_PULLUP);
  pinMode(BTN_PRINT,  INPUT_PULLUP);
  pinMode(BTN_CLEAR,  INPUT_PULLUP);

  // Ultrasonic
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Scale UART: RX=18, TX=17
  ScaleSerial.begin(9600, SERIAL_8N1, 18, 17);

  // Printer UART: TX=16, RX=15
  PrinterSerial.begin(9600, SERIAL_8N1, 15, 16);

  // TFT init
  tft.begin();
  tft.setRotation(1);  // Landscape (320x240)
  drawSplash();

  // Allocate audio buffer
  audioBuffer = (int16_t*)malloc(AUDIO_BUFFER_SIZE);
  if (!audioBuffer) {
    showError("Audio buffer alloc failed!");
    while (1);
  }

  // WiFi
  showStatus("Connecting to WiFi...", C_YELLOW);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 20) {
    delay(500);
    tries++;
  }
  wifiConnected = (WiFi.status() == WL_CONNECTED);

  // I2S microphone init
  i2sInit();

  // Reset patient data
  clearPatient();

  // Draw idle screen
  drawIdleScreen();
}

// ═══════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════
void loop() {
  static unsigned long lastDebounce = 0;
  const unsigned long DEBOUNCE_MS = 300;

  if (millis() - lastDebounce < DEBOUNCE_MS) return;

  if (digitalRead(BTN_LISTEN) == LOW) {
    lastDebounce = millis();
    handleListenAndMeasure();
  }
  else if (digitalRead(BTN_PRINT) == LOW) {
    lastDebounce = millis();
    if (patient.dataReady) {
      handlePrint();
    } else {
      showStatus("No data to print!", C_ORANGE);
      delay(1500);
      drawIdleScreen();
    }
  }
  else if (digitalRead(BTN_CLEAR) == LOW) {
    lastDebounce = millis();
    clearPatient();
    drawIdleScreen();
  }
}

// ═══════════════════════════════════════════════════════════
//  MAIN WORKFLOW: Listen + Measure
// ═══════════════════════════════════════════════════════════
void handleListenAndMeasure() {
  // Step 1: Record voice
  drawListeningScreen();
  String name = recordAndRecognizeName();
  if (name.length() == 0) name = "Unknown";
  patient.name = name;

  // Step 2: Measure height
  showStatus("Measuring height...", C_CYAN);
  float height = measureHeight();
  patient.heightCm = height;

  // Step 3: Read weight
  showStatus("Reading weight...", C_CYAN);
  float weight = readWeight();
  patient.weightKg = weight;

  // Step 4: Calculate BMI
  if (height > 0 && weight > 0) {
    float hm = height / 100.0f;
    patient.bmi = weight / (hm * hm);
    patient.bmiCategory = bmiCategory(patient.bmi);
  } else {
    patient.bmi = 0;
    patient.bmiCategory = "N/A";
  }

  patient.dataReady = true;

  // Step 5: Display results
  drawResultScreen();
}

// ═══════════════════════════════════════════════════════════
//  I2S MICROPHONE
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
  i2s_driver_install(I2S_PORT, &cfg, 0, NULL);
  i2s_set_pin(I2S_PORT, &pins);
  i2s_zero_dma_buffer(I2S_PORT);
}

// Record audio and send to Google STT, return recognized name
String recordAndRecognizeName() {
  size_t bytesRead = 0;
  size_t totalRead = 0;
  size_t bufBytes  = AUDIO_BUFFER_SIZE * sizeof(int16_t);

  // Record
  uint8_t* rawBuf = (uint8_t*)audioBuffer;
  while (totalRead < bufBytes) {
    size_t toRead = min((size_t)I2S_DMA_BUF_LEN * 2, bufBytes - totalRead);
    esp_err_t err = i2s_read(I2S_PORT, rawBuf + totalRead, toRead, &bytesRead, portMAX_DELAY);
    if (err != ESP_OK) break;
    totalRead += bytesRead;
  }

  if (!wifiConnected) {
    showStatus("WiFi not connected!", C_RED);
    delay(1500);
    return "";
  }

  showStatus("Processing voice...", C_YELLOW);
  return sendToGoogleSTT((uint8_t*)audioBuffer, totalRead);
}

// Build WAV header + base64 encode + call Google STT
String sendToGoogleSTT(uint8_t* pcmData, size_t pcmLen) {
  // Build minimal WAV in memory
  size_t wavLen = 44 + pcmLen;
  uint8_t* wav  = (uint8_t*)malloc(wavLen);
  if (!wav) return "";

  // WAV header
  uint32_t sampleRate  = SAMPLE_RATE;
  uint16_t numChannels = 1;
  uint16_t bitsPerSamp = 16;
  uint32_t byteRate    = sampleRate * numChannels * bitsPerSamp / 8;
  uint16_t blockAlign  = numChannels * bitsPerSamp / 8;

  memcpy(wav,      "RIFF", 4);
  writeU32LE(wav+4,  wavLen - 8);
  memcpy(wav+8,    "WAVE", 4);
  memcpy(wav+12,   "fmt ", 4);
  writeU32LE(wav+16, 16);
  writeU16LE(wav+20, 1);             // PCM
  writeU16LE(wav+22, numChannels);
  writeU32LE(wav+24, sampleRate);
  writeU32LE(wav+28, byteRate);
  writeU16LE(wav+32, blockAlign);
  writeU16LE(wav+34, bitsPerSamp);
  memcpy(wav+36,   "data", 4);
  writeU32LE(wav+40, pcmLen);
  memcpy(wav+44,   pcmData, pcmLen);

  // Base64 encode
  String b64 = base64Encode(wav, wavLen);
  free(wav);

  // Build JSON payload
  String payload = "{\"config\":{\"encoding\":\"LINEAR16\",\"sampleRateHertz\":16000,\"languageCode\":\"en-IN\"},\"audio\":{\"content\":\"" + b64 + "\"}}";

  // HTTPS POST
  WiFiClientSecure client;
  client.setInsecure();  // Skip cert verification (for prototype)
  HTTPClient http;
  String url = "https://speech.googleapis.com/v1/speech:recognize?key=";
  url += GOOGLE_API_KEY;
  http.begin(client, url);
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(payload);

  String result = "";
  if (code == 200) {
    String resp = http.getString();
    DynamicJsonDocument doc(4096);
    if (deserializeJson(doc, resp) == DeserializationError::Ok) {
      if (doc["results"][0]["alternatives"][0]["transcript"].is<const char*>()) {
        result = doc["results"][0]["alternatives"][0]["transcript"].as<String>();
        // Capitalize first letter of each word
        result = capitalizeWords(result);
      }
    }
  }
  http.end();
  return result;
}

// ═══════════════════════════════════════════════════════════
//  HEIGHT MEASUREMENT — HC-SR04
// ═══════════════════════════════════════════════════════════
float measureHeight() {
  float readings[5];
  int valid = 0;

  for (int i = 0; i < 5; i++) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    long duration = pulseIn(ECHO_PIN, HIGH, 30000);  // 30ms timeout
    if (duration > 0) {
      float dist = duration * SOUND_CM_US;
      float h = SENSOR_HEIGHT_CM - dist;
      if (h >= MIN_HEIGHT_CM && h <= MAX_HEIGHT_CM) {
        readings[valid++] = h;
      }
    }
    delay(60);
  }

  if (valid == 0) return 0;

  // Average valid readings
  float sum = 0;
  for (int i = 0; i < valid; i++) sum += readings[i];
  return sum / valid;
}

// ═══════════════════════════════════════════════════════════
//  WEIGHT READING — UART Scale (format: [+001.165])
// ═══════════════════════════════════════════════════════════
float readWeight() {
  ScaleSerial.flush();
  String raw = "";
  unsigned long start = millis();

  while (millis() - start < 3000) {
    while (ScaleSerial.available()) {
      char c = ScaleSerial.read();
      raw += c;
      // Look for complete packet [+001.165]
      if (c == ']') {
        int lb = raw.lastIndexOf('[');
        if (lb >= 0) {
          String pkt = raw.substring(lb + 1, raw.length() - 1);
          pkt.trim();
          // Remove + or - sign
          bool negative = pkt.startsWith("-");
          if (pkt.startsWith("+") || pkt.startsWith("-")) pkt = pkt.substring(1);
          float w = pkt.toFloat();
          if (negative) w = -w;
          if (w >= 0 && w < 300) return w;
        }
        raw = "";
      }
    }
    delay(10);
  }
  return 0;
}

// ═══════════════════════════════════════════════════════════
//  RP203 THERMAL PRINTER
// ═══════════════════════════════════════════════════════════
void handlePrint() {
  showStatus("Printing...", C_GREEN);
  printerInit();
  delay(200);

  printerBold(true);
  printerAlign(1);  // Center
  printerPrintln("===========================");
  printerPrintln("   HEALTH STATION REPORT   ");
  printerPrintln("===========================");
  printerBold(false);
  printerPrintln("");

  printerAlign(0);  // Left
  printerPrintln("Patient : " + patient.name);

  if (patient.heightCm > 0)
    printerPrintln("Height  : " + String(patient.heightCm, 1) + " cm");
  else
    printerPrintln("Height  : -- cm");

  if (patient.weightKg > 0)
    printerPrintln("Weight  : " + String(patient.weightKg, 2) + " kg");
  else
    printerPrintln("Weight  : -- kg");

  if (patient.bmi > 0) {
    printerPrintln("BMI     : " + String(patient.bmi, 1));
    printerPrintln("Status  : " + patient.bmiCategory);
  }

  printerPrintln("");
  printerAlign(1);
  printerPrintln("---------------------------");
  printerPrintln("   Thank You!");
  printerPrintln("---------------------------");
  printerPrintln("");
  printerPrintln("");
  printerPrintln("");  // Feed paper

  showStatus("Print done!", C_GREEN);
  delay(1500);
  drawResultScreen();
}

void printerInit() {
  PrinterSerial.write(0x1B); PrinterSerial.write(0x40);  // ESC @ reset
}
void printerAlign(uint8_t a) {
  PrinterSerial.write(0x1B); PrinterSerial.write(0x61); PrinterSerial.write(a);
}
void printerBold(bool on) {
  PrinterSerial.write(0x1B); PrinterSerial.write(0x45); PrinterSerial.write(on ? 1 : 0);
}
void printerPrintln(String s) {
  PrinterSerial.println(s);
  delay(50);
}

// ═══════════════════════════════════════════════════════════
//  TFT UI
// ═══════════════════════════════════════════════════════════

void drawSplash() {
  tft.fillScreen(C_BG);
  tft.setTextColor(C_ACCENT);
  tft.setTextSize(3);
  tft.setCursor(55, 80);
  tft.print("HEALTH");
  tft.setCursor(40, 120);
  tft.print("STATION");
  tft.setTextColor(C_DKGRAY);
  tft.setTextSize(1);
  tft.setCursor(90, 170);
  tft.print("ESP32-S3 Health Monitor");
  delay(2000);
}

void drawIdleScreen() {
  tft.fillScreen(C_BG);

  // Title bar
  tft.fillRect(0, 0, 320, 30, C_PANEL);
  tft.setTextColor(C_ACCENT);
  tft.setTextSize(2);
  tft.setCursor(70, 7);
  tft.print("HEALTH STATION");

  // WiFi indicator
  tft.setTextSize(1);
  tft.setTextColor(wifiConnected ? C_GREEN : C_RED);
  tft.setCursor(270, 12);
  tft.print(wifiConnected ? "WiFi OK" : "No WiFi");

  // Button guides
  int y = 55;
  drawButtonCard(10, y,      300, 45, BTN_LISTEN, "BTN 1", "Listen Name + Measure", C_ACCENT);
  drawButtonCard(10, y + 55, 300, 45, BTN_PRINT,  "BTN 2", "Print Last Data",       C_GREEN);
  drawButtonCard(10, y +110, 300, 45, BTN_CLEAR,  "BTN 3", "Clear / Reset",         C_ORANGE);

  // Bottom hint
  tft.setTextColor(C_DKGRAY);
  tft.setTextSize(1);
  tft.setCursor(80, 225);
  tft.print("Press BTN 1 to begin");
}

void drawButtonCard(int x, int y, int w, int h, int btnPin, String tag, String desc, uint16_t col) {
  tft.drawRect(x, y, w, h, col);
  tft.fillRect(x+1, y+1, 4, h-2, col);  // Left accent bar

  tft.setTextColor(col);
  tft.setTextSize(1);
  tft.setCursor(x + 14, y + 8);
  tft.print("[" + tag + "]");

  tft.setTextColor(C_WHITE);
  tft.setTextSize(1);
  tft.setCursor(x + 14, y + 24);
  tft.print(desc);
}

void drawListeningScreen() {
  tft.fillScreen(C_BG);

  tft.fillRect(0, 0, 320, 30, C_PANEL);
  tft.setTextColor(C_ACCENT);
  tft.setTextSize(2);
  tft.setCursor(70, 7);
  tft.print("HEALTH STATION");

  // Mic icon (circle rings)
  int cx = 160, cy = 110;
  tft.drawCircle(cx, cy, 35, C_RED);
  tft.drawCircle(cx, cy, 45, 0xF8C0);
  tft.drawCircle(cx, cy, 55, 0xF880);

  tft.fillCircle(cx, cy, 28, C_RED);
  tft.setTextColor(C_WHITE);
  tft.setTextSize(3);
  tft.setCursor(cx - 10, cy - 13);
  tft.print("MIC");

  tft.setTextColor(C_YELLOW);
  tft.setTextSize(2);
  tft.setCursor(55, 175);
  tft.print("LISTENING...");

  tft.setTextColor(C_LTGRAY);
  tft.setTextSize(1);
  tft.setCursor(55, 205);
  tft.print("Please say your name clearly");

  delay(300);  // Let screen draw before recording starts
}

void drawResultScreen() {
  tft.fillScreen(C_BG);

  // Title bar
  tft.fillRect(0, 0, 320, 30, C_PANEL);
  tft.setTextColor(C_ACCENT);
  tft.setTextSize(2);
  tft.setCursor(70, 7);
  tft.print("HEALTH STATION");

  // Name
  tft.fillRect(0, 32, 320, 26, 0x2104);
  tft.setTextColor(C_WHITE);
  tft.setTextSize(2);
  int nx = max(2, (int)(160 - patient.name.length() * 6));
  tft.setCursor(nx, 38);
  tft.print(patient.name);

  // Separator
  tft.drawFastHLine(0, 60, 320, C_DKGRAY);

  // Height box
  drawMetricBox(8, 65, 145, 80, "HEIGHT",
    patient.heightCm > 0 ? String(patient.heightCm, 1) + " cm" : "--- cm",
    C_ACCENT);

  // Weight box
  drawMetricBox(163, 65, 149, 80, "WEIGHT",
    patient.weightKg > 0 ? String(patient.weightKg, 2) + " kg" : "--- kg",
    C_GREEN);

  // BMI box (full width)
  uint16_t bmiColor = C_GREEN;
  if (patient.bmi > 0) {
    if      (patient.bmi < 18.5) bmiColor = C_YELLOW;
    else if (patient.bmi < 25.0) bmiColor = C_GREEN;
    else if (patient.bmi < 30.0) bmiColor = C_ORANGE;
    else                          bmiColor = C_RED;
  }
  tft.drawRect(8, 152, 304, 60, bmiColor);
  tft.fillRect(9, 153, 302, 58, 0x1082);
  tft.setTextColor(bmiColor);
  tft.setTextSize(1);
  tft.setCursor(14, 160);
  tft.print("BMI");
  tft.setTextSize(2);
  tft.setCursor(14, 172);
  if (patient.bmi > 0)
    tft.print(String(patient.bmi, 1) + "  " + patient.bmiCategory);
  else
    tft.print("N/A");

  // Bottom bar
  tft.fillRect(0, 220, 320, 20, C_PANEL);
  tft.setTextColor(C_DKGRAY);
  tft.setTextSize(1);
  tft.setCursor(10, 227);
  tft.print("BTN2: Print");
  tft.setCursor(200, 227);
  tft.print("BTN3: Clear");
}

void drawMetricBox(int x, int y, int w, int h, String label, String value, uint16_t col) {
  tft.drawRect(x, y, w, h, col);
  tft.fillRect(x+1, y+1, w-2, h-2, 0x1082);

  tft.setTextColor(col);
  tft.setTextSize(1);
  tft.setCursor(x + 6, y + 8);
  tft.print(label);

  tft.setTextColor(C_WHITE);
  tft.setTextSize(2);
  // Center value
  int vx = x + max(4, (int)(w/2 - (int)value.length() * 6));
  tft.setCursor(vx, y + 26);
  tft.print(value);
}

void showStatus(String msg, uint16_t col) {
  tft.fillRect(0, 210, 320, 30, C_PANEL);
  tft.setTextColor(col);
  tft.setTextSize(1);
  int sx = max(0, (int)(160 - msg.length() * 3));
  tft.setCursor(sx, 222);
  tft.print(msg);
}

void showError(String msg) {
  tft.fillScreen(C_BG);
  tft.setTextColor(C_RED);
  tft.setTextSize(2);
  tft.setCursor(20, 100);
  tft.print("ERROR:");
  tft.setTextColor(C_WHITE);
  tft.setTextSize(1);
  tft.setCursor(20, 130);
  tft.print(msg);
}

// ═══════════════════════════════════════════════════════════
//  HELPERS
// ═══════════════════════════════════════════════════════════

void clearPatient() {
  patient.name        = "";
  patient.weightKg    = 0;
  patient.heightCm    = 0;
  patient.bmi         = 0;
  patient.bmiCategory = "";
  patient.dataReady   = false;
}

String bmiCategory(float bmi) {
  if (bmi < 18.5)  return "Underweight";
  if (bmi < 25.0)  return "Normal";
  if (bmi < 30.0)  return "Overweight";
  return "Obese";
}

String capitalizeWords(String s) {
  s.toLowerCase();
  bool cap = true;
  for (int i = 0; i < (int)s.length(); i++) {
    if (s[i] == ' ') { cap = true; }
    else if (cap)    { s[i] = toupper(s[i]); cap = false; }
  }
  return s;
}

// Little-endian helpers for WAV header
void writeU32LE(uint8_t* buf, uint32_t val) {
  buf[0] = val & 0xFF; buf[1] = (val>>8) & 0xFF;
  buf[2] = (val>>16) & 0xFF; buf[3] = (val>>24) & 0xFF;
}
void writeU16LE(uint8_t* buf, uint16_t val) {
  buf[0] = val & 0xFF; buf[1] = (val>>8) & 0xFF;
}

// Base64 encoder (RFC 4648, no line breaks)
static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
String base64Encode(const uint8_t* data, size_t len) {
  String out;
  out.reserve(((len + 2) / 3) * 4);
  for (size_t i = 0; i < len; i += 3) {
    uint8_t b0 = data[i];
    uint8_t b1 = (i+1 < len) ? data[i+1] : 0;
    uint8_t b2 = (i+2 < len) ? data[i+2] : 0;
    out += B64[b0 >> 2];
    out += B64[((b0 & 3) << 4) | (b1 >> 4)];
    out += (i+1 < len) ? B64[((b1 & 0xF) << 2) | (b2 >> 6)] : '=';
    out += (i+2 < len) ? B64[b2 & 0x3F] : '=';
  }
  return out;
}
