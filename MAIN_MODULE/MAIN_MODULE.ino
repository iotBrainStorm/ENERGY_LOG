// Library Includes
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <ESPAsyncWebServer.h>
#include <HTTPClient.h>  // Node-Red
#include <Wire.h>        // I2C communication
#include <SPI.h>
#include <EEPROM.h>          // Settings storage
#include <SPIFFS.h>          // File system
#include <HardwareSerial.h>  // Serial communication
#include <RotaryEncoder.h>   // Encoder handling
#include "time.h"            // Time management
#include <U8g2lib.h>         // OLED display
#include <PZEM004Tv30.h>     // Power meter
#include <ArduinoJson.h>     // make json format
#include <Preferences.h>


// Pin Definitions
// -- Control Pins
#define MAIN_RELAY 19  // add 10k pull up resistance to avoid flickering issue at startup
#define PZEM_RELAY 21  // add 10k pull up resistance to avoid flickering issue at startup
#define BUZZER_PIN 13
#define RESET_BTN 35

// -- Web Server
AsyncWebServer server(80);

// -- Display Refresh time
#define DISPLAY_REFRESH_INTERVAL 1000  // ms

// -- Encoder Pins
#define ENCODER_CLK 32
#define ENCODER_DT 33
#define ENCODER_SW 34

// Settings struct
#define SETTINGS_VALID_FLAG 0xAB  // Validation flag value
#define SETTINGS_VERSION 1        // Increment this when you change Settings struct
#define SETTINGS_FLAG_ADDR 0
#define SETTINGS_VERSION_ADDR 1
#define SETTINGS_DATA_ADDR 4

// -- Communication Pins
#define ESP_COMM_TX 25   // Connected to RX (26) of secondary ESP32
#define ESP_COMM_RX 26   // Connected to TX (25) of secondary ESP32
#define PZEM_COMM_TX 16  // Connected to RX of PZEM
#define PZEM_COMM_RX 17  // Connected to TX of PZEM

// Hardware Initialization
HardwareSerial espSerial(1);  // Use Serial1 for ESP-to-ESP communication
PZEM004Tv30 pzem(Serial2, PZEM_COMM_TX, PZEM_COMM_RX);


// -- Second Core
TaskHandle_t lcdAndMenuControl;

// -- Display
// U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
U8G2_ST7920_128X64_F_SW_SPI u8g2(U8G2_R0, 18, 23, 5, 22);  //E=18, RW=23, RS=5, RST=22, PSB=GND

// -- Welcome Message
const char MSG_WELCOME[] PROGMEM = "ESP";
const char MSG_SUBTITLE[] PROGMEM = "ENERGY - LOG";
const char MSG_DEVELOPER[] PROGMEM = "developed by M.Maity";

// -- Time Management
const char* ntpServer = "pool.ntp.org";
const long gmtOffset_sec = 19800;
const int daylightOffset_sec = 0;

// -- Days Tracking
Preferences preferences;
float kwhDays = 0.0;
const unsigned long TOTAL_DAYS_INTERVAL = 10UL * 60UL * 1000UL;  // 10 minutes in ms
bool resetDaysRequested = false;

unsigned long lastTotalDaysUpdate = 0;
unsigned long deviceStartMillis = 0;

// -- Encoder
RotaryEncoder encoder(ENCODER_CLK, ENCODER_DT);
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile int encoderValue = 0;
long lastEncoderPos = 0;

// Global Variables
// -- Menu State
int menuLevel = 0;
int menuIndex[3] = { 0, 0, 0 };
bool editing = false;
bool menuActive = false;

// -- PZEM Measurements
struct Measurements {
  float voltage;
  float current;
  float power;
  float energy;
  float frequency;
  float pf;
  float uptime;
  float totalDays;

  // Constructor with default values
  Measurements()
    : voltage(000.0),
      current(0.00),
      power(0.0),
      energy(0.00),
      frequency(00.00),
      pf(0.00),
      uptime(0.0),
      totalDays(0.0) {}
};
portMUX_TYPE measureMux = portMUX_INITIALIZER_UNLOCKED;
Measurements readings;

// -- PZEM Read
bool resetKwhRequested = false;


// -- Node-Red
bool nodeRedConnected = false;
String lastNodeRedResponse = "";

// -- Safety Alert Check
const int ALERT_BEEP_DURATION = 100;  // Beep duration in ms
const int ALERT_BEEP_PAUSE = 100;     // Pause between beeps

// -- Safety protection
bool shouldTurnOff = false;
static bool protectionWasActive = false;
static unsigned long protectionClearedTime = 0;
const unsigned long PROTECTION_DELAY = 12e5;  // 20 minutes in milliseconds

// -- ESP Data Share
unsigned long lastSendEspUpdate = 0;
const unsigned long SEND_ESP_INTERVAL = 1500;

// -- WiFi Status
uint8_t wifiRSSI = 0;
String ssid = "";

// Settings Structure
struct __attribute__((packed)) Settings {
  // Communication Settings
  bool nodeRedEnabled;
  char nodeRedIP[32];

  // Protection Settings
  bool highVoltageAlert, lowVoltageAlert;
  bool highPowerAlert, lowPowerAlert;
  bool highFreqAlert, lowFreqAlert;
  bool highVProtec, LowVProtec;
  bool highPProtec;
  bool highHzProtec, lowHzProtec;

  // Feature Settings
  bool afpcEnabled;
  bool mainOutput, kWhSaver;
  bool buzzerEnabled;

  // Threshold Values
  float voltHigh, voltLow;
  float powerHigh, powerLow;
  float freqHigh, freqLow;
  float targetFactor;

  // System Settings
  int startupTime;
  float mfdPerChannel;
  int maxkWh;
  float totalDays;

  // AFPC thresholds
  int afpcLowWatt;
  int afpcHighWatt;

  // Update intervals (in milliseconds)
  int espShareInterval;
  int nodeRedInterval;
  int pzemInterval;
  int alertInterval;
};

Settings settings;
const int EEPROM_ADDR = 0;

// Menu Items
const char* mainMenu[] PROGMEM = {
  "Back", "WiFi Setup", "Node-Red", "AFPC",
  "Startup", "Safety Alert", "Safety Protec.",
  "Threshold", "Clear Data", "Main Output",
  "Restart", "Factory Reset", "Update Time",
  "Interval"
};
// Sub Menu Items
const char* wifiSetupSubmenu[] = { "Back", "Connect WiFi", "WiFi Status", "Disconnect", "Forget Wifi" };
const char* nodeRedSubmenu[] = { "Back", "Enable/Disable", "IP Address", "Port", "Status" };
const char* afpcSubmenu[] = { "Back", "Enable/Disable", "Target PF", "MFD Per Channel" };
const char* startupSubmenu[] = { "Back", "Delay Time" };
const char* safetyAlertSubmenu[] = { "Back", "High Voltage", "Low Voltage", "High Power", "Low Power", "Under Freq.", "Over Freq." };
const char* safetyProtectionSubmenu[] = { "Back", "High V Protec.", "Low V Protec.", "High P Protec.", "High Hz Protec.", "Low Hz Protec." };
const char* thresholdSubmenu[] = { "Back", "Voltage High", "Voltage Low", "Power High", "Power Low", "Freq. High", "Freq. Low", "Max kWh", "AFPC Low Watt", "AFPC High Watt" };
const char* clearDataSubmenu[] = { "Back", "Clear kWh", "Clear Days" };
const char* mainOutputSubmenu[] = { "Back", "Enable/Disable", "kWh Saver" };
const char* factoryResetSubmenu[] = { "Back", "Reset Data", "Reset Settings" };
const char* updateIntervalSubmenu[] = { "Back", "ESP Sharing", "Node-Red Update", "Sensor Update", "Safety Alert" };


// 1. Basic Utility Functions
void playBeep(int duration) {
  //  if (!settings.buzzerEnabled) return;

  digitalWrite(BUZZER_PIN, HIGH);  // Turn buzzer ON
  delay(duration);                 // Keep ON for duration
  digitalWrite(BUZZER_PIN, LOW);   // Turn buzzer OFF
}
void showMessage(const char* msg, int delay_ms = 1000) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 24, msg);
  u8g2.sendBuffer();
  delay(delay_ms);
}
void welcomeMsg() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB18_tr);
  u8g2.drawStr(0, 22, MSG_WELCOME);
  u8g2.setFont(u8g2_font_ncenR12_tr);
  u8g2.drawStr(0, 40, MSG_SUBTITLE);
  u8g2.setFont(u8g2_font_t0_11_tr);
  u8g2.drawStr(2, 60, MSG_DEVELOPER);
  u8g2.sendBuffer();
}

// 2. Input/Encoder Functions
bool buttonPressed() {
  if (digitalRead(ENCODER_SW) == LOW) {
    delay(200);
    while (digitalRead(ENCODER_SW) == LOW)
      ;
    return true;
  }
  return false;
}
void IRAM_ATTR encoderISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  encoder.tick();
  encoderValue = encoder.getPosition();
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void handleMenuControl() {
  portENTER_CRITICAL(&encoderMux);
  long pos = encoderValue;
  portEXIT_CRITICAL(&encoderMux);

  // Handle encoder rotation
  if (pos != lastEncoderPos) {
    if (pos > lastEncoderPos) {
      menuIndex[0] = constrain(menuIndex[0] + 1, 0, 13);
    } else {
      menuIndex[0] = constrain(menuIndex[0] - 1, 0, 13);
    }
    lastEncoderPos = pos;
    playBeep(30);
    drawMenu(mainMenu, 14, menuIndex[0]);
  }

  // Handle button press
  if (buttonPressed()) {
    playBeep(60);
    processSelection(menuIndex[0]);
  }
}

// 3. Display Functions
void drawMenu(const char* items[], int len, int index) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  int start = index / 5 * 5;
  for (int i = 0; i < 5 && (start + i) < len; i++) {
    int line = i;
    if ((start + i) == index) u8g2.drawStr(0, 12 + line * 12, ">");
    u8g2.drawStr(10, 12 + line * 12, items[start + i]);
  }
  u8g2.sendBuffer();
}
void showConfirmDialog(const char* message, bool& value) {
  bool dialogActive = true;
  int selection = 0;
  encoder.setPosition(0);

  while (dialogActive) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(0, 12, "Confirm");
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 28, message);

    // Draw Yes/No options
    if (selection == 0) u8g2.drawStr(0, 45, ">");
    u8g2.drawStr(10, 45, "Yes");
    if (selection == 1) u8g2.drawStr(0, 57, ">");
    u8g2.drawStr(10, 57, "No");
    u8g2.sendBuffer();

    encoder.tick();
    long pos = encoder.getPosition();
    if (pos != lastEncoderPos) {
      selection = pos % 2;
      lastEncoderPos = pos;
      playBeep(25);
    }

    if (buttonPressed()) {
      playBeep(50);
      value = (selection == 0);
      dialogActive = false;
    }
  }
}
bool showSaveConfirmDialog() {
  bool dialogActive = true;
  int selection = 0;
  encoder.setPosition(0);

  while (dialogActive) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(0, 12, "Save Changes?");

    u8g2.setFont(u8g2_font_6x12_tf);
    if (selection == 0) u8g2.drawStr(0, 45, ">");
    u8g2.drawStr(10, 45, "Yes");
    if (selection == 1) u8g2.drawStr(0, 57, ">");
    u8g2.drawStr(10, 57, "No");
    u8g2.sendBuffer();

    encoder.tick();
    long pos = encoder.getPosition();
    if (pos != lastEncoderPos) {
      selection = pos % 2;
      lastEncoderPos = pos;
      playBeep(25);
    }

    if (buttonPressed()) {
      playBeep(50);
      return (selection == 0);
    }
  }
  return false;
}

// 4. Settings Management
void loadSettings() {
  EEPROM.begin(512);  // Initialize EEPROM first

  // Check if settings are valid using flag
  uint8_t validFlag = EEPROM.read(SETTINGS_FLAG_ADDR);
  uint8_t version = EEPROM.read(SETTINGS_VERSION_ADDR);

  if (validFlag != SETTINGS_VALID_FLAG || version != SETTINGS_VERSION) {
    Serial.println("First time setup or invalid settings - loading defaults");

    // First time or invalid settings - set defaults
    settings.nodeRedEnabled = false;
    strcpy(settings.nodeRedIP, "192.168.0.1:1880");
    settings.buzzerEnabled = true;
    settings.startupTime = 60;
    settings.mfdPerChannel = 4.0f;
    settings.targetFactor = 0.9;
    settings.voltHigh = 250.0f;
    settings.voltLow = 150.0f;
    settings.powerHigh = 5000.0f;
    settings.powerLow = 100.0f;
    settings.freqHigh = 51.0f;
    settings.freqLow = 49.0f;
    settings.maxkWh = 1;

    settings.highVoltageAlert = false;
    settings.lowVoltageAlert = false;
    settings.highPowerAlert = false;
    settings.lowPowerAlert = false;
    settings.highFreqAlert = false;
    settings.lowFreqAlert = false;

    settings.highVProtec = false;
    settings.LowVProtec = false;
    settings.highPProtec = false;
    settings.highHzProtec = false;
    settings.lowHzProtec = false;
    settings.afpcEnabled = false;

    settings.mainOutput = true;
    settings.kWhSaver = false;
    settings.totalDays = 0.0;

    settings.afpcLowWatt = 100;    // Default low power threshold
    settings.afpcHighWatt = 1000;  // Default high power threshold

    settings.espShareInterval = 2;  // 1.5 second
    settings.nodeRedInterval = 30;  // 30 seconds
    settings.pzemInterval = 1;      // 1 second
    settings.alertInterval = 180;   // 3 minutes

    // Save defaults and validation flag
    EEPROM.write(SETTINGS_FLAG_ADDR, SETTINGS_VALID_FLAG);
    EEPROM.write(SETTINGS_VERSION_ADDR, SETTINGS_VERSION);
    EEPROM.put(SETTINGS_DATA_ADDR, settings);
    EEPROM.commit();

    Serial.println("Default settings saved");
  } else {
    // Load existing settings
    EEPROM.get(SETTINGS_DATA_ADDR, settings);
    Serial.println("Existing settings loaded");
  }
}

// Also update saveSettings() function
void saveSettings() {
  EEPROM.write(SETTINGS_FLAG_ADDR, SETTINGS_VALID_FLAG);
  EEPROM.put(SETTINGS_DATA_ADDR, settings);
  if (EEPROM.commit()) {
    Serial.println("Settings saved successfully");
  } else {
    Serial.println("Error saving settings!");
  }
}

void editNodeRedIP() {
  bool editing = true;
  int segment = 0;                             // Current IP segment (0-3) and port (4)
  uint8_t ipSegments[4] = { 192, 168, 0, 1 };  // Default segments
  int port = 1880;                             // Default port

  // Parse current IP and port
  char currentIP[32];
  strcpy(currentIP, settings.nodeRedIP);
  char* portStr = strchr(currentIP, ':');
  if (portStr) {
    *portStr = '\0';  // Split IP and port
    port = atoi(portStr + 1);
    sscanf(currentIP, "%d.%d.%d.%d", &ipSegments[0], &ipSegments[1],
           &ipSegments[2], &ipSegments[3]);
  }

  // First show current IP
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 24, "Current IP:");
  u8g2.drawStr(0, 36, settings.nodeRedIP);
  u8g2.drawStr(0, 55, "Hold to edit >");
  u8g2.sendBuffer();
  delay(3000);


  if (!buttonPressed()) return;  // Exit if no confirmation to edit

  while (editing) {
    encoder.setPosition(segment < 4 ? ipSegments[segment] : port);

    while (!buttonPressed()) {  // Edit current segment until button press
      u8g2.clearBuffer();
      u8g2.setFont(u8g2_font_7x14B_tr);
      u8g2.drawStr(0, 12, "Edit IP Address");

      // Show IP segments with cursor
      char ipStr[32];
      snprintf(ipStr, 32, "%d.%d.%d.%d:%d",
               ipSegments[0], ipSegments[1], ipSegments[2], ipSegments[3], port);
      u8g2.setFont(u8g2_font_6x12_tf);
      u8g2.drawStr(0, 35, ipStr);

      // Show cursor under current segment
      int cursorPos = 0;
      for (int i = 0; i < segment; i++) {
        cursorPos += (i < 4 ? (ipSegments[i] < 100 ? (ipSegments[i] < 10 ? 1 : 2) : 3) + 1
                            : 1);
      }
      u8g2.drawStr(cursorPos * 6, 45, "^");

      encoder.tick();
      long pos = encoder.getPosition();
      if (pos != lastEncoderPos) {
        if (segment < 4) {
          ipSegments[segment] = constrain(pos, 0, 255);
        } else {
          port = constrain(pos, 1, 9999);
        }
        lastEncoderPos = pos;
        playBeep(25);
      }

      u8g2.drawStr(0, 55, "Click for next");
      u8g2.sendBuffer();
    }

    segment++;
    if (segment > 4) {  // All segments edited
      if (showSaveConfirmDialog()) {
        snprintf(settings.nodeRedIP, 32, "%d.%d.%d.%d:%d",
                 ipSegments[0], ipSegments[1], ipSegments[2], ipSegments[3], port);
        saveSettings();
        showMessage("IP Saved!");
      } else {
        showMessage("Cancelled!");
      }
      editing = false;
    }
    delay(200);  // Debounce
  }
}
int adjustThreshold(const char* title, int currentValue, int minValue, int maxValue, char unit = 'V', int step = 1) {
  bool editing = true;
  int tempValue = currentValue;
  encoder.setPosition(tempValue / step);  // Divide by step for encoder position
  long lastPos = tempValue / step;

  while (editing) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(0, 12, title);

    u8g2.setFont(u8g2_font_6x12_tf);
    char valueStr[8];
    encoder.tick();
    long pos = encoder.getPosition();

    if (pos != lastPos) {
      tempValue = constrain(pos * step, minValue, maxValue);  // Multiply by step
      lastPos = pos;
      playBeep(25);
    }

    snprintf(valueStr, 8, "%d%c", tempValue, unit);
    u8g2.drawStr(45, 35, valueStr);
    u8g2.drawStr(0, 55, "Click to save");
    u8g2.sendBuffer();

    if (buttonPressed()) {
      if (showSaveConfirmDialog()) {
        showMessage("Saved!");
      } else {
        showMessage("Cancelled!");
        tempValue = currentValue;
      }
      editing = false;
    }
  }
  return tempValue;
}
float adjustFrequency(const char* title, float currentValue, float minValue, float maxValue) {
  bool editing = true;
  float tempValue = currentValue;
  int scaledValue = tempValue * 100;  // Convert to integer (e.g. 50.00 -> 5000)
  encoder.setPosition(scaledValue);
  long lastPos = scaledValue;

  while (editing) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(0, 12, title);

    u8g2.setFont(u8g2_font_6x12_tf);
    char valueStr[8];
    encoder.tick();
    long pos = encoder.getPosition();

    if (pos != lastPos) {
      scaledValue = constrain(pos, minValue * 100, maxValue * 100);
      tempValue = scaledValue / 100.0;  // Convert back to float
      lastPos = pos;
      playBeep(25);
    }

    snprintf(valueStr, 8, "%.2fHz", tempValue);
    u8g2.drawStr(45, 35, valueStr);
    u8g2.drawStr(0, 55, "Click to save");
    u8g2.sendBuffer();

    if (buttonPressed()) {
      if (showSaveConfirmDialog()) {
        showMessage("Saved!");
        editing = false;  // Add this line
        return tempValue;
      } else {
        showMessage("Cancelled!");
        editing = false;  // Add this line
        return currentValue;
      }
    }
  }
  return currentValue;
}

float adjustMfdPerChannel() {
  bool editing = true;
  float tempMfd = settings.mfdPerChannel;
  int scaledValue = tempMfd * 10;  // Convert to integer (e.g., 4.0 -> 40)
  encoder.setPosition(scaledValue);
  long lastPos = scaledValue;

  while (editing) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(0, 12, "MFD Per Chan");

    u8g2.setFont(u8g2_font_6x12_tf);
    char valueStr[8];
    encoder.tick();
    long pos = encoder.getPosition();

    if (pos != lastPos) {
      scaledValue = constrain(pos, 1, 150);  // 0.1 to 15.0
      tempMfd = scaledValue / 10.0;          // Convert back to float
      lastPos = pos;
      playBeep(25);
    }

    snprintf(valueStr, 8, "%.1f", tempMfd);
    u8g2.drawStr(45, 35, valueStr);
    u8g2.drawStr(0, 55, "Click to save");
    u8g2.sendBuffer();

    if (buttonPressed()) {
      if (showSaveConfirmDialog()) {
        showMessage("Saved!");
        return tempMfd;
      } else {
        showMessage("Cancelled!");
        return settings.mfdPerChannel;
      }
    }
  }
  return settings.mfdPerChannel;
}

void adjustTargetPF() {
  bool editing = true;
  float tempPF = settings.targetFactor;
  encoder.setPosition(tempPF * 100);  // Scale up for integer steps

  while (editing) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(0, 12, "Target PF");

    u8g2.setFont(u8g2_font_6x12_tf);
    char pf[6];
    long pos = encoder.getPosition();
    pos = constrain(pos, 50, 99);  // Limit between 0.50 and 0.99
    tempPF = pos / 100.0;
    snprintf(pf, 6, "%.2f", tempPF);

    u8g2.drawStr(45, 35, pf);
    u8g2.drawStr(0, 55, "Click to Save!");
    u8g2.sendBuffer();

    encoder.tick();
    if (pos != lastEncoderPos) {
      lastEncoderPos = pos;
      playBeep(25);
    }

    if (buttonPressed()) {
      // Show confirmation dialog
      if (showSaveConfirmDialog()) {
        settings.targetFactor = tempPF;
        saveSettings();

        showMessage("PF Saved!");
      } else {
        showMessage("Cancelled!");
      }
      editing = false;
    }
  }
}

// 5. Alert & Protection Functions
void showAlertResult(const char* alertName, bool enabled) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 24, alertName);
  u8g2.drawStr(0, 36, enabled ? "Alert Enabled" : "Alert Disabled");
  u8g2.sendBuffer();
  delay(1000);
}
void showProtectionResult(const char* protectionName, bool enabled) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 24, protectionName);
  u8g2.drawStr(0, 36, enabled ? "Protection ON" : "Protection OFF");
  u8g2.sendBuffer();
  delay(1000);
}

// 6. WiFi & Communication Functions
void connectWiFi() {
  WiFiManager wm;
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);

  // Show initial message
  u8g2.drawStr(0, 12, "AP: ESP.EnergyLog");
  u8g2.drawStr(0, 24, "IP: 192.168.4.1");
  u8g2.drawStr(0, 48, "Timeout: 60s");
  u8g2.sendBuffer();

  wm.setConfigPortalTimeout(60);
  bool success = wm.autoConnect("ESP.EnergyLog");

  if (success) {
    u8g2.clearBuffer();
    u8g2.drawStr(0, 12, "Connected!");
    u8g2.drawStr(0, 24, "IP:");
    u8g2.drawStr(0, 36, WiFi.localIP().toString().c_str());
    u8g2.sendBuffer();
    delay(3000);
  } else {
    u8g2.clearBuffer();
    u8g2.drawStr(0, 24, "Connection Failed");
    u8g2.sendBuffer();
    delay(2000);
  }
}
void checkAndConnectWiFi() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);

  if (WiFi.status() == WL_CONNECTED) {
    // Already connected, show status
    u8g2.drawStr(0, 12, "Connected to:");
    u8g2.drawStr(0, 24, WiFi.SSID().c_str());
    u8g2.drawStr(0, 36, "IP:");
    u8g2.drawStr(0, 48, WiFi.localIP().toString().c_str());
    u8g2.sendBuffer();
    delay(3000);
  } else {
    // Try to reconnect
    u8g2.drawStr(0, 12, "Reconnecting to");
    u8g2.drawStr(0, 24, "saved network...");
    u8g2.sendBuffer();

    // Try to reconnect for 10 seconds
    WiFi.begin();
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 10) {
      delay(1000);
      attempts++;
      // Update progress
      u8g2.drawStr(0, 48, "Wait...");
      u8g2.drawStr(50, 48, String(10 - attempts).c_str());
      u8g2.drawStr(62, 48, "s");
      u8g2.sendBuffer();
    }

    if (WiFi.status() == WL_CONNECTED) {
      u8g2.clearBuffer();
      u8g2.drawStr(0, 12, "Connected!");
      u8g2.drawStr(0, 24, "SSID:");
      u8g2.drawStr(0, 36, WiFi.SSID().c_str());
      u8g2.drawStr(0, 48, "IP:");
      u8g2.drawStr(0, 60, WiFi.localIP().toString().c_str());
    } else {
      u8g2.clearBuffer();
      u8g2.drawStr(0, 24, "Connection Failed!");
      u8g2.drawStr(0, 36, "Goto Connect WiFi");
    }
    u8g2.sendBuffer();
    delay(3000);
  }
}

// 7. Menu Processing Functions
void processSelection(int index) {
  // First check if "Back" was selected in main menu
  if (index == 0) {  // Back option selected
    menuActive = false;
    displayLayout();     // Redraw base layout
    displayUnits();      // Show units
    displayStatusbar();  // Show status
    return;              // Exit menu mode
  }
  int subIndex = 0;
  bool inSubmenu = true;
  const char** submenu;
  int submenuLength;
  bool confirmed = false;

  // Select appropriate submenu based on main menu selection
  switch (index) {
    case 0:  // Back option
    case 1:
      submenu = wifiSetupSubmenu;
      submenuLength = 5;
      break;
    case 2:
      submenu = nodeRedSubmenu;
      submenuLength = 5;
      break;
    case 3:
      submenu = afpcSubmenu;
      submenuLength = 4;
      break;
    case 4:
      submenu = startupSubmenu;
      submenuLength = 2;
      break;
    case 5:
      submenu = safetyAlertSubmenu;
      submenuLength = 7;
      break;
    case 6:
      submenu = safetyProtectionSubmenu;
      submenuLength = 6;
      break;  // New menu
    case 7:
      submenu = thresholdSubmenu;
      submenuLength = 10;
      break;
    case 8:
      submenu = clearDataSubmenu;
      submenuLength = 3;
      break;
    case 9:
      submenu = mainOutputSubmenu;
      submenuLength = 3;
      break;
    case 10:  // Restart option
      showConfirmDialog("Are you sure?", confirmed);
      if (confirmed) {
        showMessage("Restarting...");
        ESP.restart();  // Restart ESP32
      } else {
        showMessage("Cancelled!");
        drawMenu(mainMenu, 14, index);  // Add this line to redraw main menu
      }
      return;
    case 11:
      submenu = factoryResetSubmenu;
      submenuLength = 3;
      break;
    case 12:  // Update Time
      if (WiFi.status() == WL_CONNECTED) {
        configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
      } else {
        showMessage("No WiFi!", 2000);
      }
      return;
    case 13:
      submenu = updateIntervalSubmenu;
      submenuLength = 5;
      break;
    default: return;
  }

  encoder.setPosition(0);

  while (inSubmenu) {
    u8g2.clearBuffer();

    // Draw header
    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(0, 12, mainMenu[index]);

    // Draw submenu items
    u8g2.setFont(u8g2_font_6x12_tf);
    int start = (subIndex / 3) * 3;
    for (int i = 0; i < 3 && (start + i) < submenuLength; i++) {
      if ((start + i) == subIndex) {
        u8g2.drawStr(0, 28 + i * 12, ">");

        // Show value only for selected item
        switch (index) {
          case 1:  // WiFi Setup
            if ((start + i) == 2) {
              u8g2.drawStr(85, 12, WiFi.status() == WL_CONNECTED ? "conn" : "---");
            }
            break;

          case 2:  // Node-Red
            if ((start + i) == 1) {
              u8g2.drawStr(110, 12, settings.nodeRedEnabled ? "ON" : "OFF");
            } else if ((start + i) == 3) {
              // Extract port from IP:PORT format
              char* portStr = strchr(settings.nodeRedIP, ':');
              if (portStr) {
                u8g2.drawStr(85, 12, portStr + 1);
              }
            } else if ((start + i) == 4) {
              // Show connection status
              if (settings.nodeRedEnabled) {
                u8g2.drawStr(85, 12, nodeRedConnected ? "conn" : "---");
              } else {
                u8g2.drawStr(110, 12, "OFF");
              }
            }
            break;

          case 3:  // AFPC
            if ((start + i) == 1) {
              u8g2.drawStr(110, 12, settings.afpcEnabled ? "ON" : "OFF");
            } else if ((start + i) == 2) {
              char pf[6];
              // Add validation check
              if (isnan(settings.targetFactor) || settings.targetFactor < 0.1) {
                settings.targetFactor = 0.9;  // Default value
                saveSettings();
              }
              snprintf(pf, 6, "%.2f", settings.targetFactor);
              u8g2.drawStr(85, 12, pf);
            } else if ((start + i) == 3) {  // Add this section
              char mfd[6];
              snprintf(mfd, 6, "%.1f", settings.mfdPerChannel);
              u8g2.drawStr(85, 12, mfd);
            }
            break;

          case 4:  // Startup
            if ((start + i) == 1) {
              char time[5];
              snprintf(time, 5, "%ds", settings.startupTime);
              u8g2.drawStr(85, 12, time);
            }
            break;

          case 5:  // Safety Alert
            if ((start + i) == 1) {
              u8g2.drawStr(110, 12, settings.highVoltageAlert ? "ON" : "OFF");
            } else if ((start + i) == 2) {
              u8g2.drawStr(110, 12, settings.lowVoltageAlert ? "ON" : "OFF");
            } else if ((start + i) == 3) {
              u8g2.drawStr(110, 12, settings.highPowerAlert ? "ON" : "OFF");
            } else if ((start + i) == 4) {
              u8g2.drawStr(110, 12, settings.lowPowerAlert ? "ON" : "OFF");
            } else if ((start + i) == 5) {
              u8g2.drawStr(110, 12, settings.lowFreqAlert ? "ON" : "OFF");
            } else if ((start + i) == 6) {
              u8g2.drawStr(110, 12, settings.highFreqAlert ? "ON" : "OFF");
            }
            break;
          case 6:  // Safety Protection
            if ((start + i) == 1) {
              u8g2.drawStr(110, 12, settings.highVProtec ? "ON" : "OFF");
            } else if ((start + i) == 2) {
              u8g2.drawStr(110, 12, settings.LowVProtec ? "ON" : "OFF");
            } else if ((start + i) == 3) {
              u8g2.drawStr(110, 12, settings.highPProtec ? "ON" : "OFF");
            } else if ((start + i) == 4) {
              u8g2.drawStr(110, 12, settings.highHzProtec ? "ON" : "OFF");
            } else if ((start + i) == 5) {
              u8g2.drawStr(110, 12, settings.lowHzProtec ? "ON" : "OFF");
            }
            break;

          case 7:  // Threshold
            if ((start + i) == 1) {
              char val[6];
              snprintf(val, 6, "%dV", (int)settings.voltHigh);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 2) {
              char val[6];
              snprintf(val, 6, "%dV", (int)settings.voltLow);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 3) {
              char val[6];
              snprintf(val, 6, "%dW", (int)settings.powerHigh);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 4) {
              char val[6];
              snprintf(val, 6, "%dW", (int)settings.powerLow);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 5) {
              char val[7];
              snprintf(val, 7, "%.2fHz", settings.freqHigh);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 6) {
              char val[7];
              snprintf(val, 7, "%.2fHz", settings.freqLow);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 7) {  // Max kWh
              char val[8];
              snprintf(val, 8, "%dkWh", settings.maxkWh);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 8) {  // AFPC Low Watt
              char val[8];
              snprintf(val, 8, "%dW", settings.afpcLowWatt);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 9) {  // AFPC High Watt
              char val[8];
              snprintf(val, 8, "%dW", settings.afpcHighWatt);
              u8g2.drawStr(85, 12, val);
            }
            break;
          case 8:  // Clear Data
            if ((start + i) == 1) {
              char val[8];
              snprintf(val, 8, "%dkWh", (int)readings.energy);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 2) {
              char val[6];
              snprintf(val, 6, "%dd", (int)readings.totalDays);
              u8g2.drawStr(85, 12, val);
            }
            break;
          case 9:  // Main Output
            if ((start + i) == 1) {
              u8g2.drawStr(110, 12, settings.mainOutput ? "ON" : "OFF");
            } else if ((start + i) == 2) {
              u8g2.drawStr(110, 12, settings.kWhSaver ? "ON" : "OFF");
            }
            break;
          // In processSelection() function, modify case 13:
          case 13:                   // Update Interval
            if ((start + i) == 1) {  // ESP Sharing
              char val[8];
              snprintf(val, 8, "%ds", settings.espShareInterval);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 2) {  // Node-Red Update
              char val[8];
              snprintf(val, 8, "%ds", settings.nodeRedInterval);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 3) {  // Sensor Update
              char val[8];
              snprintf(val, 8, "%ds", settings.pzemInterval);
              u8g2.drawStr(85, 12, val);
            } else if ((start + i) == 4) {  // Safety Alert
              char val[8];
              snprintf(val, 8, "%ds", settings.alertInterval);
              u8g2.drawStr(85, 12, val);
            }
            break;
        }
      }
      u8g2.drawStr(10, 28 + i * 12, submenu[start + i]);
    }
    u8g2.sendBuffer();

    // Handle encoder
    encoder.tick();
    long pos = encoder.getPosition();
    if (pos != lastEncoderPos) {
      if (pos > lastEncoderPos) {
        subIndex = constrain(subIndex + 1, 0, submenuLength - 1);
      } else {
        subIndex = constrain(subIndex - 1, 0, submenuLength - 1);
      }
      lastEncoderPos = pos;
      playBeep(25);
    }

    // Handle button press
    if (buttonPressed()) {
      playBeep(50);
      if (subIndex == 0) {  // Back option selected
        inSubmenu = false;
        encoder.setPosition(index);
        drawMenu(mainMenu, 14, index);
      } else {
        handleSubmenuSelection(index, subIndex);
      }
    }
    vTaskDelay(1);
  }
}
void handleSubmenuSelection(int mainIndex, int subIndex) {
  if (mainIndex == 1) {  // WiFi Setup menu
    switch (subIndex) {
      case 1:  // Connect WiFi
        connectWiFi();
        break;
      case 2:  // WiFi Status
        checkAndConnectWiFi();
        break;
      case 3:  // Disconnect
        WiFi.disconnect();
        showMessage("WiFi Disconnected!");
        break;
      case 4:  // Reset WiFi
        bool confirmed = false;
        showConfirmDialog("Forgot WiFi?", confirmed);
        if (confirmed) {
          WiFiManager wm;
          wm.resetSettings();  // This erases stored credentials
          showMessage("WiFi Reset Done!");
          ESP.restart();  // Restart to apply changes
        } else {
          showMessage("Cancelled!");
        }
        break;
    }
  }
  if (mainIndex == 2) {  // Node-Red menu
    switch (subIndex) {
      case 1:  // Enable/Disable
        showConfirmDialog("Enable Node-Red?", settings.nodeRedEnabled);
        saveSettings();

        // Show result
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(0, 24, settings.nodeRedEnabled ? "Node-Red ON" : "Node-Red OFF");
        u8g2.sendBuffer();
        delay(1000);
        break;
      case 2:  // IP Address
        editNodeRedIP();
        break;
      case 3:  // Port
        {
          // Extract current port from IP:PORT format
          char currentIP[32];
          strcpy(currentIP, settings.nodeRedIP);
          char* portStr = strchr(currentIP, ':');
          int currentPort = 1880;  // Default port
          if (portStr) {
            currentPort = atoi(portStr + 1);
          }

          // Show current port first
          u8g2.clearBuffer();
          u8g2.setFont(u8g2_font_6x12_tf);
          u8g2.drawStr(0, 24, "Current Port:");
          char portDisplay[6];
          snprintf(portDisplay, 6, "%d", currentPort);
          u8g2.drawStr(0, 36, portDisplay);
          u8g2.drawStr(0, 55, "Hold to edit >");
          u8g2.sendBuffer();
          delay(3000);

          if (buttonPressed()) {
            int newPort = adjustThreshold("Edit Port", currentPort, 1, 9999, ' ');
            if (showSaveConfirmDialog()) {
              // Update port in settings.nodeRedIP
              char* portLocation = strchr(settings.nodeRedIP, ':');
              if (portLocation) {
                snprintf(portLocation + 1, 6, "%d", newPort);
              }
              saveSettings();
              showMessage("Port Saved!");
            } else {
              showMessage("Cancelled!");
            }
          }
        }
        break;
      case 4:  // Status
        if (!settings.nodeRedEnabled) {
          break;
        }
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(0, 12, "Node-RED Status");

        // Show IP and Port
        u8g2.drawStr(0, 24, settings.nodeRedIP);

        // Show connection status
        u8g2.drawStr(0, 36, nodeRedConnected ? "Connected!" : "Disconnected!");

        // Show last response
        u8g2.drawStr(0, 48, lastNodeRedResponse.c_str());

        u8g2.drawStr(0, 60, "Click to exit");
        u8g2.sendBuffer();

        while (!buttonPressed()) {
          delay(100);  // Wait for button press
        }
        break;
    }
  }
  if (mainIndex == 3) {  // AFPC menu
    switch (subIndex) {
      case 1:  // Enable/Disable
        showConfirmDialog("Enable AFPC?", settings.afpcEnabled);
        saveSettings();

        // Show result
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(0, 24, settings.afpcEnabled ? "AFPC Enabled" : "AFPC Disabled");
        u8g2.sendBuffer();
        delay(1000);
        break;

      case 2:  // Target PF
        adjustTargetPF();
        break;

      case 3:  // MFD Per Channel
        settings.mfdPerChannel = adjustMfdPerChannel();
        saveSettings();
        break;
    }
  }
  if (mainIndex == 4) {  // Startup menu
    switch (subIndex) {
      case 1:  // Delay Time
        settings.startupTime = adjustThreshold("Startup Delay", settings.startupTime, 1, 600, 's', 5);
        saveSettings();
        break;
    }
  }
  if (mainIndex == 5) {  // Safety Alert menu
    switch (subIndex) {
      case 1:  // High Voltage
        showConfirmDialog("Enable Alert?", settings.highVoltageAlert);
        saveSettings();
        showAlertResult("High Voltage", settings.highVoltageAlert);
        break;

      case 2:  // Low Voltage
        showConfirmDialog("Enable Alert?", settings.lowVoltageAlert);
        saveSettings();
        showAlertResult("Low Voltage", settings.lowVoltageAlert);
        break;

      case 3:  // High Power
        showConfirmDialog("Enable Alert?", settings.highPowerAlert);
        saveSettings();
        showAlertResult("High Power", settings.highPowerAlert);
        break;

      case 4:  // Low Power
        showConfirmDialog("Enable Alert?", settings.lowPowerAlert);
        saveSettings();
        showAlertResult("Low Power", settings.lowPowerAlert);
        break;

      case 5:  // Under Freq
        showConfirmDialog("Enable Alert?", settings.lowFreqAlert);
        saveSettings();
        showAlertResult("Under Freq", settings.lowFreqAlert);
        break;

      case 6:  // Over Freq
        showConfirmDialog("Enable Alert?", settings.highFreqAlert);
        saveSettings();
        showAlertResult("Over Freq", settings.highFreqAlert);
        break;
    }
  }
  if (mainIndex == 6) {  // Safety Protection menu
    switch (subIndex) {
      case 1:  // High V Protec.
        showConfirmDialog("Enable Protec?", settings.highVProtec);
        saveSettings();
        showProtectionResult("High Voltage", settings.highVProtec);
        break;

      case 2:  // Low V Protec.
        showConfirmDialog("Enable Protec?", settings.LowVProtec);
        saveSettings();
        showProtectionResult("Low Voltage", settings.LowVProtec);
        break;

      case 3:  // High P Protec.
        showConfirmDialog("Enable Protec?", settings.highPProtec);
        saveSettings();
        showProtectionResult("High Power", settings.highPProtec);
        break;

      case 4:  // High Hz Protec.
        showConfirmDialog("Enable Protec?", settings.highHzProtec);
        saveSettings();
        showProtectionResult("High Freq", settings.highHzProtec);
        break;

      case 5:  // Low Hz Protec.
        showConfirmDialog("Enable Protec?", settings.lowHzProtec);
        saveSettings();
        showProtectionResult("Low Freq", settings.lowHzProtec);
        break;
    }
  }
  if (mainIndex == 7) {  // Threshold menu
    switch (subIndex) {
      case 1:  // Voltage High
        settings.voltHigh = adjustThreshold("High Voltage", (int)settings.voltHigh, 150, 280);
        saveSettings();
        break;
      case 2:  // Voltage Low
        settings.voltLow = adjustThreshold("Low Voltage", (int)settings.voltLow, 120, 250);
        saveSettings();
        break;
      case 3:  // Power High
        settings.powerHigh = adjustThreshold("High Power", (int)settings.powerHigh, 100, 9900, 'W', 100);
        saveSettings();
        break;
      case 4:  // Power Low
        settings.powerLow = adjustThreshold("Low Power", (int)settings.powerLow, 100, 9900, 'W', 100);
        saveSettings();
        break;
      case 5:  // Freq High
        settings.freqHigh = adjustFrequency("High Freq.", settings.freqHigh, 49.0, 51.0);
        saveSettings();
        break;
      case 6:  // Freq Low
        settings.freqLow = adjustFrequency("Low Freq.", settings.freqLow, 49.0, 51.0);
        saveSettings();
        break;
      case 7:  // Max kWh
        settings.maxkWh = adjustThreshold("Max kWh", settings.maxkWh, 1, 9000, 'U', 5);
        saveSettings();
        break;
      case 8:  // AFPC Low Watt
        settings.afpcLowWatt = adjustThreshold("AFPC Low Watt", settings.afpcLowWatt, 1, 9900, 'W', 1);
        saveSettings();
        break;
      case 9:  // AFPC High Watt
        settings.afpcHighWatt = adjustThreshold("AFPC High Watt", settings.afpcHighWatt, 100, 9900, 'W', 50);
        saveSettings();
        break;
    }
  }
  // Update the Clear Data menu section
  if (mainIndex == 8) {      // Clear Data menu
    bool confirmed = false;  // Move declaration outside switch

    switch (subIndex) {
      case 1:  // Clear kWh
        showConfirmDialog("Clear kWh?", confirmed);
        if (confirmed) {
          resetKwhRequested = true;
          showMessage("Energy Reset!");
          delay(1000);
          return;

        } else {
          showMessage("Cancelled!");
        }
        break;

      case 2:               // Clear Days
        confirmed = false;  // Reset the flag
        showConfirmDialog("Clear Days?", confirmed);
        if (confirmed) {
          resetDaysRequested = true;
          showMessage("Days Reset!");
        } else {
          showMessage("Cancelled!");
        }
        break;
    }
  }
  if (mainIndex == 9) {  // Main Output menu
    switch (subIndex) {
      case 1:  // Enable/Disable
        showConfirmDialog("Enable Output?", settings.mainOutput);
        saveSettings();
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(0, 24, settings.mainOutput ? "Output Enabled" : "Output Disabled");
        u8g2.sendBuffer();
        delay(1000);
        break;

      case 2:  // kWh Saver
        showConfirmDialog("Enable kWh Saver?", settings.kWhSaver);
        saveSettings();
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(0, 24, settings.kWhSaver ? "kWh Saver ON" : "kWh Saver OFF");
        u8g2.sendBuffer();
        delay(1000);
        break;
    }
  }
  if (mainIndex == 11) {  // Factory Reset menu
    bool confirmed = false;

    switch (subIndex) {
      case 1:  // Reset Data
        showConfirmDialog("Are you sure?", confirmed);
        if (confirmed) {
          showMessage("Resetting Data...");

          // Reset numeric values
          settings.startupTime = 60;
          delay(10);
          settings.mfdPerChannel = 4.0;
          delay(10);
          settings.maxkWh = 1;
          delay(10);
          settings.targetFactor = 0.9;
          delay(10);
          settings.voltHigh = 245;
          delay(10);
          settings.voltLow = 120;
          delay(10);
          settings.powerHigh = 5000;
          delay(10);
          settings.powerLow = 100;
          delay(10);
          settings.freqHigh = 51;
          delay(10);
          settings.freqLow = 49;
          delay(10);
          settings.afpcLowWatt = 100;
          delay(10);
          settings.afpcHighWatt = 1000;
          delay(10);
          settings.espShareInterval = 2;
          delay(10);
          settings.nodeRedInterval = 30;
          delay(10);
          settings.pzemInterval = 1;
          delay(10);
          settings.alertInterval = 180;
          delay(10);

          saveSettings();
          delay(100);  // Wait for EEPROM write to complete
          showMessage("Data Reset Done!");
          delay(1000);
          showMessage("Restarting...");
          delay(500);
          ESP.restart();
        } else {
          showMessage("Cancelled!");
        }
        break;

      case 2:  // Reset Settings
        confirmed = false;
        showConfirmDialog("Are you sure?", confirmed);
        if (confirmed) {
          showMessage("Resetting Settings...");

          // Reset boolean settings
          settings.nodeRedEnabled = false;
          delay(10);
          settings.buzzerEnabled = true;
          delay(10);
          settings.highVoltageAlert = false;
          delay(10);
          settings.lowVoltageAlert = false;
          delay(10);
          settings.highPowerAlert = false;
          delay(10);
          settings.lowPowerAlert = false;
          delay(10);
          settings.highFreqAlert = false;
          delay(10);
          settings.lowFreqAlert = false;
          delay(10);
          settings.afpcEnabled = false;
          delay(10);
          settings.mainOutput = true;
          delay(10);
          settings.kWhSaver = false;
          delay(10);
          settings.highVProtec = false;
          delay(10);
          settings.LowVProtec = false;
          delay(10);
          settings.highPProtec = false;
          delay(10);
          settings.highHzProtec = false;
          delay(10);
          settings.lowHzProtec = false;
          delay(10);

          strcpy(settings.nodeRedIP, "192.168.0.1:1880");
          delay(50);  // Longer delay for string operation

          // Reset WiFi settings
          WiFiManager wm;
          wm.resetSettings();
          delay(100);  // Extra delay for WiFi reset

          saveSettings();
          delay(100);  // Wait for EEPROM write to complete

          showMessage("Settings Reset!");
          delay(1000);
          showMessage("Restarting...");
          delay(500);
          ESP.restart();
        } else {
          showMessage("Cancelled!");
        }
        break;
    }
  }
  if (mainIndex == 13) {  // Update Interval menu
    switch (subIndex) {
      case 1:  // ESP Sharing Interval
        settings.espShareInterval = adjustThreshold("ESP Share", settings.espShareInterval, 1, 300, 's', 1);
        saveSettings();
        break;

      case 2:  // Node-Red Update
        settings.nodeRedInterval = adjustThreshold("Node-Red", settings.nodeRedInterval, 5, 300, 's', 1);
        saveSettings();
        break;

      case 3:  // Sensor Update
        settings.pzemInterval = adjustThreshold("PZEM Update", settings.pzemInterval, 1, 60, 's', 1);
        saveSettings();
        break;

      case 4:  // Safety Alert
        settings.alertInterval = adjustThreshold("Alert Check", settings.alertInterval, 15, 600, 's', 5);
        saveSettings();
        break;
    }
  }
}
// 8. Others Functions
void sendDataToNodeRed() {
  static unsigned long lastUpdate = 0;
  if (millis() - lastUpdate < (settings.nodeRedInterval * 1000)) return;
  lastUpdate = millis();

  if (!settings.nodeRedEnabled || WiFi.status() != WL_CONNECTED) {
    return;  // Exit if Node-RED is disabled or WiFi not connected
  }

  HTTPClient http;

  // Get IP and port from settings
  char ip[32];
  strcpy(ip, settings.nodeRedIP);
  char* portStr = strchr(ip, ':');
  if (!portStr) return;  // Invalid format
  *portStr = '\0';
  String url = "http://" + String(ip) + ":" + String(portStr + 1) + "/pzem-data";

  http.begin(url);
  http.setTimeout(5000);
  http.addHeader("Content-Type", "application/json");

  // Get thread-safe copy of measurements
  portENTER_CRITICAL(&measureMux);
  Measurements current = readings;
  portEXIT_CRITICAL(&measureMux);

  // Create JSON payload manually
  String jsonPayload = "{";
  jsonPayload += "\"voltage\":" + String(current.voltage, 1) + ",";
  jsonPayload += "\"current\":" + String(current.current, 2) + ",";
  jsonPayload += "\"power\":" + String(current.power, 1) + ",";
  jsonPayload += "\"energy\":" + String(current.energy, 1) + ",";
  jsonPayload += "\"pf\":" + String(current.pf, 2) + ",";
  jsonPayload += "\"frequency\":" + String(current.frequency, 1) + ",";
  jsonPayload += "\"uptime\":" + String(current.uptime, 1) + ",";
  jsonPayload += "\"totalDays\":" + String(current.totalDays, 1);
  jsonPayload += "}";

  int httpResponseCode = http.POST(jsonPayload);

  if (httpResponseCode > 0) {
    nodeRedConnected = true;
    lastNodeRedResponse = String(httpResponseCode);
  } else {
    nodeRedConnected = false;
    lastNodeRedResponse = http.errorToString(httpResponseCode);
  }

  http.end();
}

void shareData() {
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck < (settings.espShareInterval * 1000)) return;
  lastCheck = millis();

  StaticJsonDocument<1024> doc;

  // Take mutex before reading values
  portENTER_CRITICAL(&measureMux);
  Measurements current = readings;  // Take a snapshot
  portEXIT_CRITICAL(&measureMux);

  // Use the snapshot values
  doc["v"] = String(current.voltage, 1);
  doc["i"] = String(current.current, 2);
  doc["p"] = String(current.power, 1);
  doc["e"] = String(current.energy, 2);
  doc["f"] = String(current.frequency, 2);
  doc["pf"] = String(current.pf, 2);
  doc["up"] = String(current.uptime, 1);
  doc["d"] = String(kwhDays, 1);

  // All threshold values & settings
  doc["vh"] = String(settings.voltHigh, 1);
  doc["vl"] = String(settings.voltLow, 1);
  doc["ph"] = String(settings.powerHigh, 1);
  doc["pl"] = String(settings.powerLow, 1);
  doc["fh"] = String(settings.freqHigh, 2);
  doc["fl"] = String(settings.freqLow, 2);
  doc["tpf"] = String(settings.targetFactor, 2);
  doc["mfd"] = String(settings.mfdPerChannel, 2);
  doc["max"] = settings.maxkWh;
  doc["st"] = settings.startupTime;
  doc["pfl"] = settings.afpcLowWatt;
  doc["pfh"] = settings.afpcHighWatt;

  // Interval Values
  doc["esi"] = settings.espShareInterval;
  doc["nri"] = settings.nodeRedInterval;
  doc["pzi"] = settings.pzemInterval;
  doc["sai"] = settings.alertInterval;

  // Status flags
  doc["hva"] = settings.highVoltageAlert;
  doc["lva"] = settings.lowVoltageAlert;
  doc["hpa"] = settings.highPowerAlert;
  doc["lpa"] = settings.lowPowerAlert;
  doc["hfa"] = settings.highFreqAlert;
  doc["lfa"] = settings.lowFreqAlert;

  // Protection flags
  doc["hvp"] = settings.highVProtec;
  doc["lvp"] = settings.LowVProtec;
  doc["hpp"] = settings.highPProtec;
  doc["hhp"] = settings.highHzProtec;
  doc["lhp"] = settings.lowHzProtec;

  // Feature flags
  doc["afpc"] = settings.afpcEnabled;
  doc["out"] = settings.mainOutput;
  doc["kwhs"] = settings.kWhSaver;

  // Send with start/end markers
  espSerial.print('S');
  serializeJson(doc, espSerial);
  espSerial.print('E');
}

bool connectToSavedWiFi() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 12, "Connecting WiFi...");
  u8g2.sendBuffer();

  WiFi.mode(WIFI_STA);
  WiFi.begin();  // Try to connect to saved network

  int attempts = 0;
  const int MAX_ATTEMPTS = 5;

  while (attempts < MAX_ATTEMPTS) {
    if (WiFi.status() == WL_CONNECTED) {
      // Success - show connection details
      u8g2.clearBuffer();
      u8g2.drawStr(0, 12, "WiFi Connected!");
      u8g2.drawStr(0, 24, "SSID:");
      u8g2.drawStr(0, 36, WiFi.SSID().c_str());
      u8g2.drawStr(0, 48, "IP:");
      u8g2.drawStr(0, 60, WiFi.localIP().toString().c_str());
      u8g2.sendBuffer();
      delay(2000);
      return true;
    }

    // Update progress on display
    u8g2.clearBuffer();
    u8g2.drawStr(0, 12, "Connecting WiFi...");
    u8g2.drawStr(0, 24, "Attempt:");
    char attemptStr[2];
    sprintf(attemptStr, "%d", attempts + 1);
    u8g2.drawStr(60, 24, attemptStr);
    u8g2.drawStr(0, 36, "of 5");
    u8g2.sendBuffer();

    delay(1000);
    attempts++;
  }

  // Connection failed
  u8g2.clearBuffer();
  u8g2.drawStr(0, 12, "WiFi Failed!");
  u8g2.drawStr(0, 24, "Continuing...");
  u8g2.drawStr(0, 36, "Use WiFi Setup");
  u8g2.drawStr(0, 48, "menu to connect");
  u8g2.sendBuffer();
  delay(2000);
  return false;
}

void configDateTime() {
  if (WiFi.status() != WL_CONNECTED) {
    showMessage("No WiFi!", 2000);
    return;
  }

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 12, "Setting Time...");
  u8g2.sendBuffer();

  // Configure NTP
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

  // Try to get time with timeout
  int attempts = 0;
  const int MAX_ATTEMPTS = 5;
  bool timeSet = false;
  struct tm timeinfo;

  while (attempts < MAX_ATTEMPTS && !timeSet) {
    if (getLocalTime(&timeinfo)) {
      timeSet = true;
    } else {
      attempts++;
      u8g2.clearBuffer();
      u8g2.drawStr(0, 12, "Syncing Time...");
      char attemptStr[16];
      snprintf(attemptStr, 16, "Attempt: %d/5", attempts);
      u8g2.drawStr(0, 24, attemptStr);
      u8g2.sendBuffer();
      delay(1000);
    }
  }

  if (timeSet) {
    char timeStr[9];
    char dateStr[11];
    strftime(timeStr, sizeof(timeStr), "%H:%M:%S", &timeinfo);
    strftime(dateStr, sizeof(dateStr), "%d/%m/%Y", &timeinfo);

    u8g2.clearBuffer();
    u8g2.drawStr(0, 12, "Time Updated!");
    u8g2.drawStr(0, 24, timeStr);
    u8g2.drawStr(0, 36, dateStr);
    u8g2.sendBuffer();
  } else {
    u8g2.clearBuffer();
    u8g2.drawStr(0, 12, "Time Sync Failed");
    u8g2.drawStr(0, 24, "Check Internet");
    u8g2.sendBuffer();
  }

  delay(2000);
}

void performSafetyCheck() {
  int remainingTime = settings.startupTime;
  int totalTime = settings.startupTime;
  bool safeToStart = true;
  bool manualOverride = false;

  // Bar parameters
  const int barMaxWidth = 120;  // Maximum width of progress bar
  const int barHeight = 6;      // Height of progress bar
  const int barX = 4;           // X position of bar
  const int barY = 40;          // Y position of bar

  while (remainingTime > 0 || !safeToStart) {
    // Get real-time measurements
    portENTER_CRITICAL(&measureMux);
    readings.voltage = pzem.voltage();      // Test value
    readings.frequency = pzem.frequency();  // Test value
    portEXIT_CRITICAL(&measureMux);
    delay(100);

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);

    if (!isnan(readings.voltage)) {

      // Display voltage at top right with status
      char voltStr[10];
      dtostrf(readings.voltage, 6, 2, voltStr);
      u8g2.drawStr(62, 9, voltStr);
      u8g2.drawStr(100, 9, "V");

      if (readings.voltage > settings.voltHigh) {
        u8g2.drawStr(0, 9, "high V");
        safeToStart = false;
      } else if (readings.voltage < settings.voltLow) {
        u8g2.drawStr(0, 9, "low V");
        safeToStart = false;
      } else {
        u8g2.drawStr(0, 9, "normal");
      }

      // Display frequency at right with status
      char freqStr[10];
      dtostrf(readings.frequency, 5, 2, freqStr);
      u8g2.drawStr(62, 23, freqStr);
      u8g2.drawStr(100, 23, "Hz");

      if (readings.frequency > settings.freqHigh) {
        u8g2.drawStr(0, 23, "high fre.");
        safeToStart = false;
      } else if (readings.frequency < settings.freqLow) {
        u8g2.drawStr(0, 23, "undr fre.");
        safeToStart = false;
      } else {
        u8g2.drawStr(0, 23, "normal");
      }

      // Show countdown or override message at bottom
      if (!safeToStart) {
        u8g2.drawStr(0, 60, "press push to turn on!");
        if (digitalRead(RESET_BTN) == HIGH) {
          manualOverride = true;
          break;
        }
      } else {

        // Draw progress bar
        int barWidth = map(totalTime - remainingTime, 0, totalTime, 0, barMaxWidth);

        // Draw bar frame
        u8g2.drawFrame(barX, barY, barMaxWidth, barHeight);

        // Draw filled portion
        if (barWidth > 0) {
          u8g2.drawBox(barX, barY, barWidth, barHeight);
        }

        u8g2.drawStr(4, 60, "wait for...");
        char timeStr[8];
        sprintf(timeStr, "%d s", remainingTime);
        u8g2.drawStr(80, 60, timeStr);
        remainingTime--;
      }

      u8g2.sendBuffer();
      delay(1000);
    }

    // Reset safety flag if values return to normal
    if (readings.voltage >= settings.voltLow && readings.voltage <= settings.voltHigh && readings.frequency >= settings.freqLow && readings.frequency <= settings.freqHigh) {
      safeToStart = true;
    }
  }

  // If startup successful or manually overridden
  if (safeToStart || manualOverride) {
    u8g2.clearBuffer();
    u8g2.drawStr(31, 35, "Starting...");
    u8g2.sendBuffer();
    digitalWrite(BUZZER_PIN, HIGH);
    delay(1500);
    digitalWrite(BUZZER_PIN, LOW);
    delay(1000);
  }
}

// 9. Main Output
void controlMainOutput() {

  portENTER_CRITICAL(&measureMux);
  Measurements current = readings;
  portEXIT_CRITICAL(&measureMux);

  bool currentProtectionActive = false;
  static bool waitingForDelay = false;

  // Check other conditions
  if (!settings.mainOutput) {
    shouldTurnOff = true;
    if (!menuActive) {
      clearLCD(57, 41, 69, 10);
      u8g2.setFont(u8g2_font_t0_11_tr);
      u8g2.drawStr(59, 50, "MAIN: OFF");
      u8g2.sendBuffer();
    }
    return;

  } else if (settings.kWhSaver && current.energy >= settings.maxkWh) {
    shouldTurnOff = true;
    if (!menuActive) {
      clearLCD(57, 41, 69, 10);
      u8g2.setFont(u8g2_font_t0_11_tr);
      u8g2.drawStr(59, 50, "kWh SAVER");
      u8g2.sendBuffer();
    }
    return;

  } else if ((settings.highVProtec && current.voltage > settings.voltHigh) || (settings.LowVProtec && current.voltage < settings.voltLow) || (settings.highPProtec && current.power > settings.powerHigh) || (settings.highHzProtec && current.frequency > settings.freqHigh) || (settings.lowHzProtec && current.frequency < settings.freqLow)) {
    currentProtectionActive = true;
    waitingForDelay = false;  // Reset wait state if protection active again
    if (!menuActive) {
      clearLCD(57, 41, 69, 10);
      u8g2.setFont(u8g2_font_t0_11_tr);
      u8g2.drawStr(59, 50, "PRO. TRIG.");
      u8g2.sendBuffer();
    }

  } else {
    shouldTurnOff = false;
  }

  // Handle protection states and timing
  if (currentProtectionActive) {
    protectionWasActive = true;
    protectionClearedTime = millis();  // Update time while protection is active
    shouldTurnOff = true;
  } else if (protectionWasActive) {
    // Protection cleared but we're in waiting period
    if (!waitingForDelay) {
      // First time entering wait state
      protectionClearedTime = millis();
      waitingForDelay = true;
    }

    // Calculate remaining wait time
    unsigned long elapsedTime = millis() - protectionClearedTime;
    unsigned long remainingTime = PROTECTION_DELAY - elapsedTime;
    int minutes = remainingTime / 60000;
    int seconds = (remainingTime % 60000) / 1000;

    // Check if wait time completed or reset pressed
    if (elapsedTime >= PROTECTION_DELAY || digitalRead(RESET_BTN) == HIGH) {
      protectionWasActive = false;
      waitingForDelay = false;
      shouldTurnOff = false;
    } else {
      shouldTurnOff = true;  // Keep relay OFF during wait
      char timeStr[32];
      snprintf(timeStr, sizeof(timeStr), "Wait: %02d:%02d", minutes, seconds);
      if (!menuActive) {
        clearLCD(57, 41, 69, 10);
        u8g2.setFont(u8g2_font_t0_11_tr);
        u8g2.drawStr(59, 50, timeStr);
        u8g2.sendBuffer();
      }
    }
  } else {
    shouldTurnOff = false;
  }

  // Control relay based on final state
  digitalWrite(MAIN_RELAY, shouldTurnOff ? HIGH : LOW);
}

// 9. Display functions
void clearLCD(const long x, uint8_t y, uint8_t wid, uint8_t hig) {
  /*  box wid is right x, box height is below y
      where font wid is right x, font height is upper y
  */
  u8g2.setDrawColor(0);
  u8g2.drawBox(x, y, wid, hig);
  u8g2.setDrawColor(1);
}
void displayLayout() {
  u8g2.clearBuffer();
  u8g2.drawFrame(0, 0, 128, 64);
  u8g2.drawLine(54, 1, 54, 62);
  u8g2.drawLine(1, 39, 126, 39);
  u8g2.sendBuffer();
}

void displayValues() {
  u8g2.setFont(u8g2_font_t0_11_tr);
  char buffer[16];

  portENTER_CRITICAL(&measureMux);
  Measurements current = readings;  // Take a snapshot
  portEXIT_CRITICAL(&measureMux);

  // Voltage
  dtostrf(current.voltage, 0, 1, buffer);  // Just convert to string
  clearLCD(2, 3, 43, 9);
  u8g2.drawStr(3, 12, buffer);
  u8g2.sendBuffer();

  // Current
  dtostrf(current.current, 0, 2, buffer);
  clearLCD(2, 15, 43, 9);
  u8g2.drawStr(3, 24, buffer);
  u8g2.sendBuffer();

  // Frequency
  dtostrf(current.frequency, 0, 2, buffer);
  clearLCD(2, 27, 37, 9);
  u8g2.drawStr(3, 36, buffer);
  u8g2.sendBuffer();

  // Uptime
  dtostrf(current.uptime, 0, 1, buffer);
  clearLCD(2, 41, 43, 9);
  u8g2.drawStr(3, 50, buffer);
  u8g2.sendBuffer();

  // Total days
  dtostrf(current.totalDays, 0, 1, buffer);
  clearLCD(2, 52, 43, 9);
  u8g2.drawStr(3, 61, buffer);
  u8g2.sendBuffer();

  // Power factor
  dtostrf(current.pf, 0, 2, buffer);
  clearLCD(57, 3, 43, 9);
  u8g2.drawStr(59, 12, buffer);
  u8g2.sendBuffer();

  // Power
  dtostrf(current.power, 0, 1, buffer);
  clearLCD(57, 15, 57, 9);
  u8g2.drawStr(59, 24, buffer);
  u8g2.sendBuffer();

  // Energy
  dtostrf(current.energy, 0, 2, buffer);
  clearLCD(57, 27, 49, 9);
  u8g2.drawStr(59, 36, buffer);
  u8g2.sendBuffer();
}

void displayUnits() {
  u8g2.setFont(u8g2_font_t0_11_tr);
  u8g2.drawStr(46, 12, "V");
  u8g2.drawStr(113, 12, "PF");
  u8g2.drawStr(46, 24, "A");
  u8g2.drawStr(118, 24, "W");
  u8g2.drawStr(40, 36, "Hz");
  u8g2.drawStr(107, 36, "kWh");
  u8g2.drawStr(46, 50, "H");
  u8g2.drawStr(46, 61, "D");
  u8g2.sendBuffer();
}
void displayStatusbar() {
  u8g2.setFont(u8g2_font_t0_11_tr);
  if (WiFi.status() == WL_CONNECTED) {
    clearLCD(58, 52, 9, 9);
    u8g2.drawStr(59, 61, "W");  //for wifi connection
    u8g2.sendBuffer();
  } else {
    clearLCD(58, 52, 9, 9);
    u8g2.sendBuffer();
  }

  if (settings.nodeRedEnabled) {
    clearLCD(70, 52, 9, 9);
    u8g2.drawStr(72, 61, "R");  //for node red connection
    u8g2.sendBuffer();
  } else {
    clearLCD(70, 52, 9, 9);
    u8g2.sendBuffer();
  }

  if (settings.afpcEnabled) {
    clearLCD(86, 52, 12, 9);
    u8g2.drawStr(85, 61, "PF");  //for node red connection
    u8g2.sendBuffer();
  } else {
    clearLCD(86, 52, 12, 9);
    u8g2.sendBuffer();
  }

  // Protection Status - Show 'P' if any protection is active
  if (settings.highVProtec || settings.LowVProtec || settings.highPProtec || settings.highHzProtec || settings.lowHzProtec) {
    clearLCD(103, 52, 9, 9);
    u8g2.drawStr(105, 61, "P");
    u8g2.sendBuffer();
  } else {
    clearLCD(103, 52, 9, 9);
    u8g2.sendBuffer();
  }

  // Alert Status - Show 'A' if any alert is active
  if (settings.highVoltageAlert || settings.lowVoltageAlert || settings.highPowerAlert || settings.lowPowerAlert || settings.highFreqAlert || settings.lowFreqAlert) {
    clearLCD(117, 52, 9, 9);
    u8g2.drawStr(119, 61, "A");
    u8g2.sendBuffer();
  } else {
    clearLCD(117, 52, 9, 9);
    u8g2.sendBuffer();
  }
}
void displayDateAndTime() {
  if (shouldTurnOff) return;  // for showing protection message
  struct tm timeinfo;
  if (getLocalTime(&timeinfo)) {
    char dateStr[8];
    char timeStr[8];

    // Format date as DD/MM
    strftime(dateStr, sizeof(dateStr), "%d/%m", &timeinfo);
    // Format time as HH:MM
    strftime(timeStr, sizeof(timeStr), "%H:%M", &timeinfo);

    u8g2.setFont(u8g2_font_t0_11_tr);
    clearLCD(57, 41, 69, 10);
    u8g2.drawStr(59, 50, dateStr);  // Show date
    u8g2.drawStr(95, 50, timeStr);  // Show time
    u8g2.sendBuffer();
  } else {
    // Show dashes if time not available
    if ((WiFi.status() == WL_CONNECTED)) {
      configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
      struct tm timeinfo;
    }
    clearLCD(57, 41, 69, 10);
    u8g2.setFont(u8g2_font_t0_11_tr);
    u8g2.drawStr(59, 50, "--/--");
    u8g2.drawStr(95, 50, "--:--");
    u8g2.sendBuffer();
  }
}

void showMainDisplay() {
  static unsigned long lastDisplayUpdate = 0;
  if (millis() - lastDisplayUpdate >= DISPLAY_REFRESH_INTERVAL) {
    displayLayout();
    displayValues();
    displayUnits();
    displayStatusbar();
    displayDateAndTime();
    lastDisplayUpdate = millis();
  }
}

// 10. PZEM Functions
void updatePzemReadings() {
  digitalWrite(PZEM_RELAY, LOW);
  unsigned long currentMillis = millis();
  float ut = currentMillis / 36e5;

  static unsigned long lastUpdate = 0;
  if (currentMillis - lastUpdate < (settings.pzemInterval * 1000)) return;
  float td = (currentMillis - lastUpdate) / 864e5;
  kwhDays += td;
  lastUpdate = currentMillis;

  //  portENTER_CRITICAL(&measureMux);
  // Generate realistic random values for testing
  //  readings.voltage = 220.0 + random(-500, 500) / 100.0;    // 215.00 to 225.00V
  //  readings.current = random(0, 1000) / 100.0;              // 0.00 to 10.00A
  //  readings.power = readings.voltage * readings.current;     // Calculated from V*A
  //  readings.energy += readings.power / 3600000.0;           // Add kWh per second
  //  readings.frequency = 50.0 + random(-20, 20) / 100.0;     // 49.80 to 50.20Hz
  //  readings.pf = 0.85 + random(0, 15) / 100.0;             // 0.85 to 1.00
  //  readings.uptime = millis() / 3600000.0;                  // Hours
  //  readings.totalDays = settings.totalDays;                 // From settings

  readings.voltage = pzem.voltage();
  readings.current = pzem.current();
  readings.power = pzem.power();
  // readings.power = random(0, 100000) / 100.0;
  readings.energy = pzem.energy();
  readings.frequency = pzem.frequency();
  readings.pf = pzem.pf();
  // readings.pf = 0.35 + random(0, 65) / 100.0;
  readings.uptime = ut;
  readings.totalDays = kwhDays;

  // Reset Energy
  if (resetKwhRequested) {
    if (pzem.resetEnergy()) {
      Serial.println("Energy Reset Done!");
      resetKwhRequested = false;
      showMessage("Restarting...");
      ESP.restart();
    }
  }
  // Reset Days
  if (resetDaysRequested) {
    Serial.println("Days Reset Done!");
    resetDaysValues();
    resetDaysRequested = false;
    showMessage("Restarting...");
    ESP.restart();
  }
}

// 11. Async Web Server
void handleGetData(AsyncWebServerRequest* request) {
  AsyncResponseStream* response = request->beginResponseStream("application/json");
  StaticJsonDocument<200> jsonDoc;

  // Take mutex before reading values
  portENTER_CRITICAL(&measureMux);
  Measurements current = readings;  // Take a snapshot
  portEXIT_CRITICAL(&measureMux);

  // Use snapshot values
  jsonDoc["voltage"] = String(current.voltage, 1);
  jsonDoc["current"] = String(current.current, 2);
  jsonDoc["power"] = String(current.power, 1);
  jsonDoc["energy"] = String(current.energy, 2);
  jsonDoc["frequency"] = String(current.frequency, 2);
  jsonDoc["pf"] = String(current.pf, 2);
  jsonDoc["days"] = String(current.totalDays, 1);
  jsonDoc["uptime"] = String(current.uptime, 1);

  serializeJson(jsonDoc, *response);
  request->send(response);
}

// 12. Satety Features
void checkSafetyAlerts() {
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck < (settings.alertInterval * 1000)) return;
  lastCheck = millis();

  // Get measurements once
  portENTER_CRITICAL(&measureMux);
  Measurements current = readings;
  portEXIT_CRITICAL(&measureMux);

  // Check alerts without repeated mutex locks
  bool alertsTriggered = ((settings.highVoltageAlert && current.voltage > settings.voltHigh) || (settings.lowVoltageAlert && current.voltage < settings.voltLow) || (settings.highPowerAlert && current.power > settings.powerHigh) || (settings.lowPowerAlert && current.power < settings.powerLow) || (settings.highFreqAlert && current.frequency > settings.freqHigh) || (settings.lowFreqAlert && current.frequency < settings.freqLow));

  if (alertsTriggered) {
    digitalWrite(BUZZER_PIN, HIGH);
    vTaskDelay(ALERT_BEEP_DURATION / portTICK_PERIOD_MS);
    digitalWrite(BUZZER_PIN, LOW);
    vTaskDelay(ALERT_BEEP_PAUSE / portTICK_PERIOD_MS);
    digitalWrite(BUZZER_PIN, HIGH);
    vTaskDelay(ALERT_BEEP_DURATION / portTICK_PERIOD_MS);
    digitalWrite(BUZZER_PIN, LOW);
    vTaskDelay(ALERT_BEEP_PAUSE / portTICK_PERIOD_MS);
    digitalWrite(BUZZER_PIN, HIGH);
    vTaskDelay(ALERT_BEEP_DURATION / portTICK_PERIOD_MS);
    digitalWrite(BUZZER_PIN, LOW);
    vTaskDelay(ALERT_BEEP_PAUSE / portTICK_PERIOD_MS);
  }
}

// Days Tracking
void saveTotalDays() {
  unsigned long now = millis();
  if (now - lastTotalDaysUpdate >= TOTAL_DAYS_INTERVAL) {
    preferences.putFloat("days", kwhDays);
    Serial.printf("Saved days to flash: %.2f\n", kwhDays);
  }
}
void resetDaysValues() {
  kwhDays = 0.0;
  preferences.putFloat("days", kwhDays);
  Serial.println("Days value reset to 0");
}


// 13. Core Functions
void setup() {
  // 1. Initialize Serial Communications
  Serial.begin(115200);
  espSerial.begin(115200, SERIAL_8N1, ESP_COMM_RX, ESP_COMM_TX);
  Serial2.begin(9600, SERIAL_8N1, 16, 17);  //for PZEM

  // 2. Initialize Hardware First!
  pinMode(MAIN_RELAY, OUTPUT);
  pinMode(PZEM_RELAY, OUTPUT);
  pinMode(RESET_BTN, INPUT);
  pinMode(ENCODER_SW, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(MAIN_RELAY, HIGH);
  digitalWrite(PZEM_RELAY, HIGH);

  // 3. Initialize I2C and Display
  Wire.begin(22, 23);
  u8g2.begin();

  // 4. Show Welcome Message
  welcomeMsg();
  delay(3000);

  // 5. Stability Wait Period
  const int WAIT_TIME = 15;
  for (int i = WAIT_TIME; i > 0; i--) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 24, "Wait for stability...");
    char timeStr[16];
    snprintf(timeStr, sizeof(timeStr), "Time: %d sec", i);
    u8g2.drawStr(0, 48, timeStr);
    u8g2.sendBuffer();
    delay(1000);
  }

  // Double beep after stability
  digitalWrite(BUZZER_PIN, HIGH);
  delay(300);
  digitalWrite(BUZZER_PIN, LOW);
  delay(100);
  digitalWrite(BUZZER_PIN, HIGH);
  delay(300);
  digitalWrite(BUZZER_PIN, LOW);
  delay(100);

  // 6. Initialize Components
  // Hardware
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 12, "Hardware Init...");
  u8g2.sendBuffer();
  delay(500);

  // Encoder
  u8g2.drawStr(0, 24, "Encoder Setup...");
  u8g2.sendBuffer();
  attachInterrupt(digitalPinToInterrupt(ENCODER_CLK), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_DT), encoderISR, CHANGE);
  encoder.setPosition(0);
  delay(500);

  // Storage
  u8g2.drawStr(0, 36, "Storage Init...");
  u8g2.sendBuffer();
  EEPROM.begin(512);
  if (!SPIFFS.begin(true)) {
    u8g2.drawStr(0, 48, "SPIFFS Error!");
  } else {
    u8g2.drawStr(0, 48, "SPIFFS OK");
  }

  u8g2.sendBuffer();
  delay(500);

  preferences.begin("energy-meter", false);
  kwhDays = preferences.getFloat("days", 0.0);
  u8g2.drawStr(0, 60, "Days Fetched!");
  u8g2.sendBuffer();
  delay(500);


  // 7. Load Settings
  u8g2.clearBuffer();
  u8g2.drawStr(0, 12, "Loading Settings...");
  u8g2.sendBuffer();
  loadSettings();
  // initializeUptimeTracking();
  delay(500);

  // 8. WiFi Connection
  u8g2.clearBuffer();
  u8g2.drawStr(0, 12, "WiFi Setup...");
  u8g2.sendBuffer();
  delay(500);

  if (connectToSavedWiFi()) {
    // 9. Time Configuration
    configDateTime();
  }
  delay(500);

  // In setup(), replace the web server section with:
  // 10. Start Web server
  if ((WiFi.status() == WL_CONNECTED)) {
    // Show server starting message
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 12, "Starting Server...");
    u8g2.sendBuffer();
    delay(500);

    server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
      request->send(SPIFFS, "/index.html", "text/html");
    });

    // Show routes setup progress
    u8g2.drawStr(0, 24, "Setting routes...");
    u8g2.sendBuffer();
    delay(200);

    // Routes for static files
    server.on("/style.css", HTTP_GET, [](AsyncWebServerRequest* request) {
      request->send(SPIFFS, "/style.css", "text/css");
    });
    u8g2.drawStr(0, 36, "/style.css");
    u8g2.sendBuffer();
    delay(100);

    server.on("/table.svg", HTTP_GET, [](AsyncWebServerRequest* request) {
      request->send(SPIFFS, "/table.svg", "image/svg+xml");
    });
    u8g2.drawStr(0, 48, "/table.svg");
    u8g2.sendBuffer();
    delay(100);

    server.on("/plug_icon.svg", HTTP_GET, [](AsyncWebServerRequest* request) {
      request->send(SPIFFS, "/plug_icon.svg", "image/svg+xml");
    });
    u8g2.drawStr(0, 60, "/plug_icon.svg");
    u8g2.sendBuffer();
    delay(100);

    server.on("/sensor.json", HTTP_GET, handleGetData);
    server.begin();

    // Show success message with IP
    u8g2.clearBuffer();
    u8g2.drawStr(0, 12, "Server Started!");
    u8g2.drawStr(0, 24, "IP Address:");
    u8g2.drawStr(0, 36, WiFi.localIP().toString().c_str());
    u8g2.sendBuffer();
    delay(2000);

  } else {
    // Show offline mode message
    u8g2.clearBuffer();
    u8g2.drawStr(0, 12, "WiFi Failed!");
    u8g2.drawStr(0, 24, "Starting in");
    u8g2.drawStr(0, 36, "Offline Mode");
    u8g2.sendBuffer();
    delay(2000);
  }
  // Start PZEM


  // 11. System Ready
  u8g2.clearBuffer();
  u8g2.drawStr(0, 24, "System Ready!");
  u8g2.sendBuffer();
  digitalWrite(PZEM_RELAY, LOW);
  delay(2000);

  // 12. Safety Check
  performSafetyCheck();

  // 13. Show Main Display
  showMainDisplay();

  // 14. Assign second core for PZEM readings
  // xTaskCreatePinnedToCore(
  //   loop2,               // Task function
  //   "LCD MENU",          // Name
  //   8192,                // Stack size
  //   NULL,                // Params
  //   1,                   // Priority
  //   &lcdAndMenuControl,  // Task handle
  //   0                    // Core 0 (WiFi usually runs on core 1)
  // );

  espSerial.println("HELLO");  // For Handshaking
  delay(50);
}

void loop() {
  // unsigned long currentMillis = millis();
  // unsigned long lastDisplay = 0;
  // const unsigned long DISPLAY_INTERVAL = 100;  // ms

  updatePzemReadings();
  saveTotalDays();
  sendDataToNodeRed();
  shareData();

  if (!menuActive && buttonPressed()) {
    menuActive = true;
    playBeep(50);
    encoder.setPosition(0);
    drawMenu(mainMenu, 14, 0);
  }

  if (menuActive) {
    handleMenuControl();
  } else {
    displayValues();
    displayDateAndTime();
    // unsigned long now = millis();
    // if (now - lastDisplay > DISPLAY_INTERVAL) {
    //   displayValues();
    //   displayDateAndTime();
    //   lastDisplay = now;
    // }
  }
  controlMainOutput();
  checkSafetyAlerts();
}

// void loop2(void* parameter) {
//   unsigned long lastDisplay = 0;
//   const unsigned long DISPLAY_INTERVAL = 100;  // ms

//   for (;;) {
//     if (menuActive) {
//       handleMenuControl();
//     } else {
//       unsigned long now = millis();
//       if (now - lastDisplay > DISPLAY_INTERVAL) {
//         displayValues();
//         displayDateAndTime();
//         lastDisplay = now;
//       }
//       if (buttonPressed()) {
//         menuActive = true;
//         playBeep(50);
//         encoder.setPosition(0);
//         drawMenu(mainMenu, 14, 0);
//       }
//     }
//     controlMainOutput();
//     checkSafetyAlerts();

//     vTaskDelay(1);
//   }
//   UBaseType_t watermark = uxTaskGetStackHighWaterMark(NULL);
//   if (watermark < 512) {
//     Serial.printf("Warning: Stack low! Watermark: %u\n", watermark);
//   }
// }
