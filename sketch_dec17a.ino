#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <MAX30100.h>
#include <MAX30100_PulseOximeter.h> // أو ملف خوارزمية Maxim المستخدم لديك

// ESP32 + MAX30100 + SSD1306 (128 x 64). Both sensors share I2C.
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr uint32_t I2C_CLOCK_HZ = 100000;
constexpr int SCREEN_WIDTH = 128;
constexpr int SCREEN_HEIGHT = 64;
constexpr int OLED_RESET = -1;
constexpr uint8_t OLED_ADDRESS = 0x3C;
const char *AP_SSID = "Heart Rate";
const char *AP_PASSWORD = "123456789";
WebServer server(80);
bool apReady = false;
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET,
                         I2C_CLOCK_HZ, I2C_CLOCK_HZ);
bool oledReady = false;

// Original working MAX30100 configuration and measurement algorithm.
constexpr LEDCurrent LED_CURRENT = MAX30100_LED_CURR_27_1MA;
constexpr unsigned long REPORT_INTERVAL_MS = 1000;
constexpr unsigned long SAMPLE_TIMEOUT_MS = 500;
constexpr uint16_t CONTACT_MIN = 5000;
constexpr uint16_t CLIPPING_LEVEL = 65000;
constexpr int SETTLING_SAMPLES = 200;
constexpr int AVERAGE_SAMPLES = 4;
constexpr int WINDOW_SAMPLES = 100;
constexpr int UPDATE_SAMPLES = 25;
constexpr int PPG_SAMPLES = 125; // Five seconds at 25 samples/second.
MAX30100 sensor;
const char *startupError = nullptr;
uint16_t rawIr = 0, rawRed = 0;
unsigned long lastSampleMs = 0, lastReportMs = 0;
bool sampleSeen = false;
uint32_t irWindow[WINDOW_SAMPLES], redWindow[WINDOW_SAMPLES];
int windowCount = 0, settlingCount = 0, averageCount = 0;
uint32_t irSum = 0, redSum = 0;
bool windowReady = false;
int32_t heartRate = 0, spo2 = 0;
int8_t heartRateValid = 0, spo2Valid = 0;
uint16_t ppg[PPG_SAMPLES];
int ppgHead = 0, ppgCount = 0;

enum SignalState {
  SIG_NO_DATA, SIG_NO_CONTACT, SIG_CLIPPED, SIG_MEASURING, SIG_PARTIAL, SIG_VALID, SIG_SENSOR_ERROR
};

// Explicit prototypes keep Arduino's sketch preprocessing predictable.
SignalState signalState();
const char *stateName(SignalState state);
bool canShowHR(SignalState state);
bool canShowSpO2(SignalState state);
int acquisitionProgress(SignalState state);
void centerText(const char *s, int x, int y, int w, uint8_t size = 1);

SignalState signalState() {
  if (startupError) return SIG_SENSOR_ERROR;
  if (!sampleSeen || millis() - lastSampleMs >= SAMPLE_TIMEOUT_MS) return SIG_NO_DATA;
  if (rawIr < CONTACT_MIN || rawRed < CONTACT_MIN) return SIG_NO_CONTACT;
  if (rawIr >= CLIPPING_LEVEL || rawRed >= CLIPPING_LEVEL) return SIG_CLIPPED;
  if (!windowReady) return SIG_MEASURING;
  return heartRateValid && spo2Valid ? SIG_VALID : SIG_PARTIAL;
}

const char *stateName(SignalState state) {
  switch (state) {
  case SIG_NO_DATA: return "no_data";
  case SIG_NO_CONTACT: return "no_contact";
  case SIG_CLIPPED: return "clipped";
  case SIG_MEASURING: return "measuring";
  case SIG_PARTIAL: return "partial";
  case SIG_VALID: return "valid";
  default: return "sensor_error";
  }
}

bool canShowHR(SignalState state) {
  return (state == SIG_VALID || state == SIG_PARTIAL) && heartRateValid;
}

bool canShowSpO2(SignalState state) {
  return (state == SIG_VALID || state == SIG_PARTIAL) && spo2Valid;
}

int acquisitionProgress(SignalState state) {
  if (state == SIG_VALID || state == SIG_PARTIAL) return 100;
  if (state != SIG_MEASURING) return 0;
  const int done = settlingCount + windowCount * AVERAGE_SAMPLES + averageCount;
  const int total = SETTLING_SAMPLES + WINDOW_SAMPLES * AVERAGE_SAMPLES;
  return constrain(done * 100 / total, 0, 100);
}

// ================= OLED UI =================
void centerText(const char *s, int x, int y, int w, uint8_t size) {
  display.setTextSize(size);
  int width = strlen(s) * 6 * size;
  display.setCursor(x + max(0, (w - width) / 2), y);
  display.print(s);
}

void header() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);
  display.setTextSize(1);
  // Small filled heart icon.
  display.fillCircle(4, 3, 3, SSD1306_WHITE);
  display.fillCircle(9, 3, 3, SSD1306_WHITE);
  display.fillTriangle(1, 4, 12, 4, 6, 10, SSD1306_WHITE);
  display.setCursor(16, 1);
  display.print("HEART MON");
  // Compact access point badge.
  display.drawRoundRect(99, 0, 29, 11, 3, SSD1306_WHITE);
  display.setCursor(102, 2);
  display.print(apReady ? " AP " : "OFF ");
  display.drawFastHLine(0, 13, 128, SSD1306_WHITE);
}

void drawMetric(int x, const char *label, int32_t value, bool valid,
                const char *unit) {
  display.drawRoundRect(x, 16, 62, 34, 4, SSD1306_WHITE);
  centerText(label, x, 19, 62);
  char buf[12];
  if (valid) snprintf(buf, sizeof(buf), "%ld", (long)value);
  else strcpy(buf, "--");
  centerText(buf, x, 27, 62, strlen(buf) <= 4 ? 2 : 1);
  centerText(unit, x, 42, 62);
}

void drawOLED() {
  if (!oledReady) return;
  SignalState state = signalState();
  header();
  if (state == SIG_VALID || state == SIG_PARTIAL) {
    drawMetric(0, "HEART RATE", heartRate, canShowHR(state), "BPM");
    drawMetric(66, "SpO2", spo2, canShowSpO2(state), "%");
    // Inverted status strip for strong contrast.
    display.fillRoundRect(0, 53, 128, 11, 3, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    centerText(state == SIG_VALID ? "SIGNAL VALID" : "HOLD FINGER STILL",
               0, 55, 128);
    display.setTextColor(SSD1306_WHITE);
  } else {
    const char *title = "";
    const char *hint = "";
    switch (state) {
    case SIG_NO_DATA: title = "NO DATA"; hint = "Check MAX30100"; break;
    case SIG_NO_CONTACT: title = "READY"; hint = "Place your finger"; break;
    case SIG_CLIPPED: title = "CLIPPED"; hint = "Reposition finger"; break;
    case SIG_MEASURING: title = "READING"; hint = "Keep finger still"; break;
    default: title = "ERROR"; hint = "Check MAX30100"; break;
    }
    centerText(title, 0, 19, 128, 2);
    centerText(hint, 0, 39, 128);
    if (state == SIG_MEASURING) {
      display.drawRoundRect(4, 53, 120, 10, 3, SSD1306_WHITE);
      int pixels = acquisitionProgress(state) * 114 / 100;
      if (pixels > 0) display.fillRect(7, 56, pixels, 4, SSD1306_WHITE);
    } else {
      centerText(apReady ? "192.168.4.1" : "AP NOT AVAILABLE", 0, 55, 128);
    }
  }
  display.display();
}

void showBoot() {
  if (!oledReady) return;
  header();
  centerText("STARTING", 0, 23, 128, 2);
  centerText("Initializing sensor", 0, 46, 128);
  display.display();
}

// ================= Measurement =================
void resetMeasurement() {
  settlingCount = windowCount = averageCount = 0;
  irSum = redSum = 0;
  windowReady = false;
  heartRateValid = spo2Valid = 0;
  ppgHead = ppgCount = 0;
}

void collectSample(uint16_t ir, uint16_t red) {
  if (ir < CONTACT_MIN || red < CONTACT_MIN ||
      ir >= CLIPPING_LEVEL || red >= CLIPPING_LEVEL) {
    resetMeasurement();
    return;
  }
  if (settlingCount < SETTLING_SAMPLES) {
    ++settlingCount;
    return;
  }
  irSum += ir;
  redSum += red;
  if (++averageCount < AVERAGE_SAMPLES) return;
  uint32_t avgIR = irSum / AVERAGE_SAMPLES;
  irWindow[windowCount] = avgIR;
  redWindow[windowCount] = redSum / AVERAGE_SAMPLES;
  ppg[ppgHead] = (uint16_t)avgIR;
  ppgHead = (ppgHead + 1) % PPG_SAMPLES;
  if (ppgCount < PPG_SAMPLES) ++ppgCount;
  irSum = redSum = 0;
  averageCount = 0;
  if (++windowCount < WINDOW_SAMPLES) return;
  maxim_heart_rate_and_oxygen_saturation(
      irWindow, WINDOW_SAMPLES, redWindow,
      &spo2, &spo2Valid, &heartRate, &heartRateValid);
  windowReady = true;
  windowCount = WINDOW_SAMPLES - UPDATE_SAMPLES;
  memmove(irWindow, irWindow + UPDATE_SAMPLES, windowCount * sizeof(irWindow[0]));
  memmove(redWindow, redWindow + UPDATE_SAMPLES, windowCount * sizeof(redWindow[0]));
}

void serviceSensor() {
  if (startupError) return;
  if (sampleSeen && millis() - lastSampleMs >= SAMPLE_TIMEOUT_MS) {
    sampleSeen = false;
    resetMeasurement();
    sensor.resetFifo();
  }
  sensor.update();
  while (sensor.getRawValues(&rawIr, &rawRed)) {
    lastSampleMs = millis();
    sampleSeen = true;
    collectSample(rawIr, rawRed);
  }
}

// ================= Embedded offline dashboard =================
// Regular adjacent string literals avoid Arduino auto-prototype generation inside JavaScript.
const char DASHBOARD[] PROGMEM =
    "\n\n\n\n\n\n\n\n\n\n\n\n\n  \n"
    "     svg\nHEART RATEESP32 · Personal monitoring prototype\n"
    "     Connecting...\n"
    "  \n\nLive sensor dashboard\n"
    "Real-time optical pulse and oxygen saturation estimates from your MAX30100 sensor.\n"
    "     svgHeart rate\n--BPM\nAwaiting valid estimate\n"
    "     svgOxygen saturation\n--%\nAwaiting valid estimate\n"
    "     25 Hz\nLatest 5 seconds · auto-scaled optical signal\n\"Infrared\nWaiting for optical samples\n5 s agoTime →Now\n"
    "     LIVE\nConnecting\nWaiting for the device to respond.\nInitial  acquisition0%\nKeep your finger steady for a  stable reading.\n"
    "     Infrared raw--ADC  counts\n"
    "     Red raw--ADC  counts\n"
    "     Connected clients--Wi-Fi  access point\n"
    "     Device IP192.168.4.1Local  network\n"
    "     Educational prototype only — algorithm validity is not clinical accuracy. Not  a medical device. The PPG trace is optical, not an ECG. Readings stay on the ESP32 local network.Not updated yet\n\n\n\n\n";

void sendLiveData() {
  SignalState state = signalState();
  bool fresh = state != SIG_NO_DATA && state != SIG_SENSOR_ERROR;
  String json;
  json.reserve(1500);
  json = "{\"state\":\"";
  json += stateName(state);
  json += "\",\"hr\":";
  if (canShowHR(state)) json += heartRate; else json += "null";
  json += ",\"spo2\":";
  if (canShowSpO2(state)) json += spo2; else json += "null";
  json += ",\"ir\":";
  if (fresh) json += rawIr; else json += "null";
  json += ",\"red\":";
  if (fresh) json += rawRed; else json += "null";
  json += ",\"progress\":";
  json += acquisitionProgress(state);
  json += ",\"clients\":";
  json += WiFi.softAPgetStationNum();
  json += ",\"ip\":\"";
  json += WiFi.softAPIP().toString();
  json += "\",\"ppg\":[";
  if (fresh && state != SIG_NO_CONTACT && state != SIG_CLIPPED) {
    int first = (ppgHead - ppgCount + PPG_SAMPLES) % PPG_SAMPLES;
    for (int i = 0; i < ppgCount; ++i) {
      if (i > 0) json += ',';
      json += ppg[(first + i) % PPG_SAMPLES];
    }
  }
  json += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void setupAccessPoint() {
  WiFi.mode(WIFI_AP);
  IPAddress address(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  bool configured = WiFi.softAPConfig(address, address, subnet);
  apReady = configured && WiFi.softAP(AP_SSID, AP_PASSWORD);
  if (!apReady) {
    Serial.println("Wi-Fi AP failed. Sensor monitoring continues.");
    return;
  }
  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html; charset=utf-8", DASHBOARD);
  });
  server.on("/api/live", HTTP_GET, sendLiveData);
  server.on("/favicon.ico", HTTP_GET, []() { server.send(204, "text/plain", ""); });
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
  Serial.printf("Wi-Fi: %s\nDashboard: http://%s/\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());
}

void reportSerial() {
  SignalState state = signalState();
  Serial.printf("Status=%s", stateName(state));
  if (state != SIG_NO_DATA && state != SIG_SENSOR_ERROR)
    Serial.printf(" | IR=%u | Red=%u", (unsigned)rawIr, (unsigned)rawRed);
  Serial.print(" | HR=");
  if (canShowHR(state)) Serial.printf("%ld BPM", (long)heartRate);
  else Serial.print("--");
  Serial.print(" | SpO2=");
  if (canShowSpO2(state)) Serial.printf("%ld%%", (long)spo2);
  else Serial.print("--");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  setupAccessPoint();
  if (!Wire.setPins(SDA_PIN, SCL_PIN)) {
    startupError = "I2C pin configuration failed.";
    Serial.println(startupError);
    return;
  }
  bool sensorReady = sensor.begin();
  Wire.setClock(I2C_CLOCK_HZ);
  oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, true, false);
  if (oledReady) showBoot();
  else Serial.println("OLED initialization failed. Web dashboard continues.");
  if (!sensorReady) {
    startupError = "MAX30100 initialization failed.";
    Serial.println(startupError);
    drawOLED();
    return;
  }
  sensor.setSamplingRate(MAX30100_SAMPRATE_100HZ);
  sensor.setLedsPulseWidth(MAX30100_SPC_PW_1600US_16BITS);
  sensor.setHighresModeEnabled(true);
  sensor.setLedsCurrent(LED_CURRENT, LED_CURRENT);
  sensor.setMode(MAX30100_MODE_SPO2_HR);
  sensor.resetFifo();
  lastReportMs = millis();
  Serial.println("MAX30100 ready. Place your finger on the sensor.");
  drawOLED();
}

void loop() {
  // Drain sensor FIFO before and after serving network or OLED work.
  serviceSensor();
  if (apReady) server.handleClient();
  serviceSensor();
  unsigned long now = millis();
  if (now - lastReportMs >= REPORT_INTERVAL_MS) {
    lastReportMs = now;
    reportSerial();
    drawOLED();
    serviceSensor();
  }
  delay(1);
}