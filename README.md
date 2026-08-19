# 🚀 Smart IoT Health Station (v4)

## 📝 Overview
✨ **AI Generated** ✨

The **Smart IoT Health Station (v4)** is a professional-grade, fully automated health assessment kiosk powered by the ESP32-S3. Designed for clinics, gyms, or public health initiatives, it provides a frictionless, zero-touch experience for measuring vital physical metrics.

The station seamlessly integrates multiple hardware components: an HC-SR04 ultrasonic sensor measures height, while a dedicated UART scale reads weight to automatically calculate the user's Body Mass Index (BMI). To enhance accessibility, the system utilizes an INMP441 I2S microphone paired with the Google Speech-to-Text REST API to capture the patient's name via voice. Results are displayed locally on a crisp ILI9341 TFT screen and can be instantly printed using an attached thermal receipt printer.

Beyond the physical hardware, the ESP32-S3 hosts an advanced, responsive web dashboard built with `ESPAsyncWebServer` and Server-Sent Events (SSE). This dashboard allows remote operators to view live measurements, trigger print commands, and modify system settings (WiFi, API keys, sensor calibration) which are persistently saved to the device's flash memory via LittleFS.

## 🛠️ Tech Stack
- **Type:** Medical IoT / Smart Kiosk
- **Microcontroller:** ESP32-S3 (requires PSRAM for audio buffering)
- **Hardware:** 
  - ILI9341 TFT Display (SPI)
  - INMP441 I2S Omnidirectional Microphone
  - HC-SR04 Ultrasonic Sensor (Height)
  - UART Digital Weight Scale
  - UART Thermal Receipt Printer
  - Tactile Push Buttons (Measure, Print, Clear)
- **Libraries:** `ESPAsyncWebServer`, `AsyncTCP`, `LittleFS`, `ArduinoJson`, `Adafruit_ILI9341`, `driver/i2s.h`
- **Cloud Integrations:** Google Cloud Speech-to-Text API
- **Web UI:** Embedded HTML/CSS/JS with asynchronous polling and SSE for real-time progress overlays.

## ⚙️ Setup & Usage
- **Hardware Wiring:**
  - **TFT (SPI):** MOSI \u2192 11, MISO \u2192 13, CLK \u2192 12, CS \u2192 10, DC \u2192 9, RST \u2192 8
  - **Mic (I2S):** SCK \u2192 41, WS \u2192 42, SD \u2192 2 (L/R to GND)
  - **Ultrasonic:** TRIG \u2192 4, ECHO \u2192 5
  - **Scale (UART1):** RX \u2192 18, TX \u2192 17 (9600 baud)
  - **Printer (UART2):** TX \u2192 16, RX \u2192 15 (Configurable baud)
  - **Buttons:** Listen \u2192 6, Print \u2192 7, Clear \u2192 21 (Active LOW)
- **Firmware Flashing:** 
  - Ensure your ESP32-S3 board settings have **PSRAM Enabled**.
  - Set the Partition Scheme to **"Default 4MB with spiffs"** (or LittleFS equivalent) to allow space for the settings file.
- **Operation:**
  1. Boot the device. If it cannot find `settings.json`, it will use default parameters and attempt to connect to the predefined WiFi.
  2. Access the web dashboard via the IP address shown on the TFT display.
  3. Navigate to `/settings` in the web UI to input your Google STT API key and calibrate the `Sensor Height` (distance from the ultrasonic sensor to the floor).
  4. Press the physical 'Listen' button or use the web dashboard to initiate a measurement. The device will record audio, calculate metrics, and display the final BMI.

---
<div align="center">
  <h3>Developed by <b>Pixio Innovation</b></h3>
  <p><i>Coded By Navii</i></p>
</div>
