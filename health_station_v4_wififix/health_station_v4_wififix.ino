#include <WiFi.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <HardwareSerial.h>

// ================== PIN DEFINITIONS ==================
#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8
#define TFT_MOSI 11
#define TFT_CLK  12
#define TFT_MISO 13

#define TRIG_PIN  4
#define ECHO_PIN  5

// Scale on Serial1 (RX=18, TX=17)
HardwareSerial ScaleSerial(1);

// TFT
Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_MOSI, TFT_CLK, TFT_RST, TFT_MISO);

AsyncWebServer server(80);
AsyncEventSource events("/events");

// ================== CONFIG ==================
struct Config {
  String wifi_ssid = "SWM";
  String wifi_pass = "12345678";
  float sensor_height_cm = 200.0;
  int scale_baud = 9600;
  String language = "en";
  String device_name = "Smart Height-Weight Station";
};

Config config;

float current_height_cm = 0.0;
float current_weight_kg = 0.0;
String last_name = "";
int last_age = 0;
bool measuring = false;

unsigned long last_measure_time = 0;

// ================== LOAD / SAVE SETTINGS ==================
void loadSettings() {
  if (!LittleFS.begin()) {
    Serial.println("LittleFS Mount Failed");
    return;
  }
  File file = LittleFS.open("/settings.json", "r");
  if (!file) {
    Serial.println("No settings file, creating default...");
    saveSettings();
    return;
  }

  DynamicJsonDocument doc(1024);
  DeserializationError error = deserializeJson(doc, file);
  file.close();

  if (!error) {
    config.wifi_ssid = doc["wifi_ssid"] | config.wifi_ssid;
    config.wifi_pass = doc["wifi_pass"] | config.wifi_pass;
    config.sensor_height_cm = doc["sensor_height_cm"] | config.sensor_height_cm;
    config.scale_baud = doc["scale_baud"] | config.scale_baud;
    config.language = doc["language"] | config.language;
    config.device_name = doc["device_name"] | config.device_name;
  }
}

void saveSettings() {
  DynamicJsonDocument doc(1024);
  doc["wifi_ssid"] = config.wifi_ssid;
  doc["wifi_pass"] = config.wifi_pass;
  doc["sensor_height_cm"] = config.sensor_height_cm;
  doc["scale_baud"] = config.scale_baud;
  doc["language"] = config.language;
  doc["device_name"] = config.device_name;

  File file = LittleFS.open("/settings.json", "w");
  if (file) {
    serializeJson(doc, file);
    file.close();
    Serial.println("Settings saved to LittleFS");
  }
}

// ================== ULTRASONIC SENSOR ==================
float getHeightCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  float distance_cm = duration * 0.0343 / 2.0;

  if (distance_cm < 5 || distance_cm > 400) return 0;
  float height = config.sensor_height_cm - distance_cm;
  return (height < 50) ? 0 : height;
}

// ================== SCALE READING WITH DEBUG ==================
String rawScaleData = "";


void readAndDebugScale() {
  while (ScaleSerial.available()) {
    char c = ScaleSerial.read();

    // Detailed raw byte debug
    Serial.printf("Scale Raw: 0x%02X '%c'\n", (uint8_t)c, isprint(c) ? c : '.');

    if (c == '\n' || c == '\r') {
      if (rawScaleData.length() > 0) {
        Serial.println("=== SCALE FULL LINE ===> " + rawScaleData);

        float w = parseWeight(rawScaleData);
        if (w > 0.5) {
          current_weight_kg = w;
          Serial.printf("→ WEIGHT UPDATED: %.3f kg\n\n", w);
          updateTFT();                    // Optional: refresh display immediately
        } else {
          Serial.println("→ Parse failed or invalid weight");
        }
        rawScaleData = "";
      }
    } 
    else if (isprint(c) || c == '+' || c == '.' || c == '-') {
      rawScaleData += c;
    }
  }
}

// ================== FIXED WEIGHT PARSER (Works with your scale) ==================
float parseWeight(String str) {
  str.trim();
  
  // Remove leading '+' if present
  if (str.startsWith("+")) {
    str = str.substring(1);
  }

  // Now str should be like "055.310" or "054.985"
  // Convert directly to float
  float weight = str.toFloat();

  // Safety check
  if (weight < 0.5 || weight > 300.0) {
    return 0.0;
  }

  return weight;
}
// ================== TFT DISPLAY ==================
void updateTFT() {
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);

  tft.setCursor(20, 20);
  tft.println(config.device_name);

  tft.setTextSize(3);
  tft.setCursor(30, 70);
  tft.setTextColor(ILI9341_CYAN);
  tft.print(current_height_cm, 1);
  tft.println(" cm");

  tft.setCursor(30, 130);
  tft.setTextColor(ILI9341_YELLOW);
  tft.print(current_weight_kg, 1);
  tft.println(" kg");

  if (last_name.length() > 0) {
    tft.setTextSize(2);
    tft.setCursor(20, 200);
    tft.setTextColor(ILI9341_GREEN);
    tft.print("Name: ");
    tft.println(last_name);

    tft.setCursor(20, 230);
    tft.print("Age : ");
    tft.print(last_age);
    tft.println(" yrs");
  }
}

// ================== WEB INTERFACE (Updated) ==================
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <title>Smart Height-Weight Station</title>
  <style>
    body { font-family: Arial; text-align: center; background: #0a0a0a; color: #0f0; margin:0; padding:20px;}
    .data { font-size: 3.2em; margin: 25px; }
    button { padding: 15px 30px; font-size: 1.3em; margin: 10px; background:#006600; color:white; border:none; border-radius:8px;}
    input { padding: 12px; font-size: 1.1em; width: 320px; margin: 8px; }
    .voice { margin-top: 30px; }
  </style>
</head>
<body>
  <h1 id="title">Smart Height-Weight Station</h1>
  
  <div class="data">
    Height: <span id="height">0.0</span> cm<br><br>
    Weight: <span id="weight">0.0</span> kg
  </div>

  <button onclick="measure()">Measure Now</button>
  <button onclick="printData()">Print</button>
  <button onclick="clearData()">Clear</button>

  <h2>Enter Person Details</h2>
  <input type="text" id="name" placeholder="Full Name" />
  <input type="number" id="age" placeholder="Age" min="1" max="120" />
  <button onclick="savePerson()">Save Name & Age</button>

  <div class="voice">
    <h2>Voice Recognition (Name + Age)</h2>
    <button onclick="startVoice()">🎤 Speak (e.g. "My name is Naveen, I am 28 years old")</button>
    <p id="voiceResult" style="color:#ff0;"></p>
  </div>

  <script>
    const evtSource = new EventSource("/events");
    evtSource.onmessage = function(e) {
      const data = JSON.parse(e.data);
      document.getElementById("height").textContent = data.height.toFixed(1);
      document.getElementById("weight").textContent = data.weight.toFixed(1);
      document.getElementById("title").textContent = data.device_name || "Smart Station";
    };

    function measure() { fetch('/api/measure'); }
    function printData() { fetch('/api/print'); }
    function clearData() { fetch('/api/clear'); }

    function savePerson() {
      const name = document.getElementById("name").value.trim();
      const age = parseInt(document.getElementById("age").value);
      if (name) {
        fetch('/api/person', {
          method: 'POST',
          headers: {'Content-Type': 'application/json'},
          body: JSON.stringify({name: name, age: age || 0})
        }).then(() => alert("Saved!"));
      }
    }

    function startVoice() {
      const SpeechRecognition = window.SpeechRecognition || window.webkitSpeechRecognition;
      if (!SpeechRecognition) {
        alert("Voice recognition not supported in this browser");
        return;
      }
      const recognition = new SpeechRecognition();
      recognition.lang = 'en-US';
      recognition.interimResults = false;

      recognition.onresult = function(event) {
        const transcript = event.results[0][0].transcript;
        document.getElementById("voiceResult").textContent = "Heard: " + transcript;

        fetch('/api/voice', {
          method: 'POST',
          headers: {'Content-Type': 'application/json'},
          body: JSON.stringify({text: transcript})
        });
      };

      recognition.onerror = () => document.getElementById("voiceResult").textContent = "Voice error. Try again.";
      recognition.start();
    }
  </script>
</body>
</html>
)rawliteral";

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  Serial.println("\n\n=== Smart Height-Weight Station Starting ===");

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  tft.begin();
  tft.setRotation(1);
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(20, 100);
  tft.println("Initializing...");

  loadSettings();

  ScaleSerial.begin(config.scale_baud, SERIAL_8N1, 18, 17);
  Serial.printf("Scale UART started at %d baud\n", config.scale_baud);

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.begin(config.wifi_ssid.c_str(), config.wifi_pass.c_str());
  Serial.print("Connecting to WiFi");
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 25) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? "\nWiFi Connected! IP: " + WiFi.localIP().toString() : "\nWiFi Failed");

  // ===================== WEB ROUTES =====================
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send_P(200, "text/html", index_html);
  });

  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest *request){
    DynamicJsonDocument doc(512);
    doc["height"] = current_height_cm;
    doc["weight"] = current_weight_kg;
    doc["name"] = last_name;
    doc["age"] = last_age;
    doc["device_name"] = config.device_name;
    String json;
    serializeJson(doc, json);
    request->send(200, "application/json", json);
  });

  server.on("/api/measure", HTTP_GET, [](AsyncWebServerRequest *request){
    measuring = true;
    request->send(200, "text/plain", "Measuring...");
  });

  server.on("/api/print", HTTP_GET, [](AsyncWebServerRequest *request){
    Serial.printf("PRINT REQUEST → Name: %s | Age: %d | Height: %.1f cm | Weight: %.1f kg\n",
                  last_name.c_str(), last_age, current_height_cm, current_weight_kg);
    request->send(200, "text/plain", "Data sent to printer (Serial Debug)");
  });

  server.on("/api/clear", HTTP_GET, [](AsyncWebServerRequest *request){
    last_name = "";
    last_age = 0;
    request->send(200, "text/plain", "Data Cleared");
  });

  // Save Name & Age
  server.on("/api/person", HTTP_POST, [](AsyncWebServerRequest *request){
    if (request->hasParam("name", true)) last_name = request->getParam("name", true)->value();
    if (request->hasParam("age", true)) last_age = request->getParam("age", true)->value().toInt();
    request->send(200, "text/plain", "Person Saved");
  });

  // Voice Input Processing (Better Parsing)
  server.on("/api/voice", HTTP_POST, [](AsyncWebServerRequest *request){
    if (request->hasParam("text", true)) {
      String text = request->getParam("text", true)->value();
      text.toLowerCase();
      Serial.println("Voice Input: " + text);

      // Improved parsing
      if (text.indexOf("name") > -1) {
        int namePos = text.indexOf("name is") + 8;
        if (namePos > 8) {
          last_name = text.substring(namePos);
          last_name = last_name.substring(0, last_name.indexOf(" i")); // rough cut
          last_name.trim();
        }
      }
      if (text.indexOf("year") > -1 || text.indexOf("old") > -1 || text.indexOf("age") > -1) {
        for (int i = 1; i <= 120; i++) {
          if (text.indexOf(String(i)) > -1) {
            last_age = i;
            break;
          }
        }
      }
      updateTFT();
    }
    request->send(200, "text/plain", "Voice processed");
  });

  events.onConnect([](AsyncEventSourceClient *client){
    client->send("connected", NULL, millis(), 1000);
  });
  server.addHandler(&events);
  server.begin();

  updateTFT();
  Serial.println("=== System Ready! ===");
}

// ================== LOOP ==================
void loop() {
  readAndDebugScale();        // ← This gives you full scale UART debug

  if (millis() - last_measure_time > 1500 || measuring) {
    current_height_cm = getHeightCm();

    if (current_height_cm > 50 || measuring) {
      measuring = false;
      updateTFT();
      delay
      

      // Send live update to web dashboard
      DynamicJsonDocument doc(256);
      doc["height"] = current_height_cm;
      doc["weight"] = current_weight_kg;
      doc["device_name"] = config.device_name;
      String json;
      serializeJson(doc, json);
      events.send(json.c_str(), "message", millis());
    }
    last_measure_time = millis();
  }

  delay(30);
}