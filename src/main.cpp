#include <Arduino.h>
#include <WiFi.h>
#include "driver/twai.h"
#include <vector>
#include "EEPROM.h"
#include "drive_mode.h"
#include "ui_manager.h"
#include "CAN_manager.h"
#include "globals.h"
#include "connection_manager.h"
#include "data_container.h"
#include <esp_now.h>
#include <esp_wifi.h>
#include "logger.h"
#include "SPIFFS.h" 


#include <driver/gpio.h>
volatile bool newESPNOWData = false;

// Globals
portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t macAddr[6];
int ID;
Logging logger;
bool frameData = false;
bool header = false;
unsigned long timer1 = 0;
unsigned long timer2 = 0;
unsigned long timer3 = 0;
VehicleData CANdata;
Settings settings;
Alerts alerts;
PreviousData prevData;
Flags flags;
Timers timers;
FrameLogging logFrames;

// ---- Event marker button ----
// GPIO 5 is driven LOW and acts as the ground leg. The switch connects it to GPIO 6,
// which uses the internal pullup, so a press pulls GPIO 6 low.
// (If you wired it the other way around, just swap these two numbers.)
#define MARK_GND_PIN 5
#define MARK_PIN     2
#define MARK_DEBOUNCE_MS 30
#define MARK_FLASH_MS    150

uint32_t markCount = 0;
unsigned long markFlashUntil = 0;

void checkMarkButton() {
  static bool lastReading = HIGH;
  static bool stableState = HIGH;
  static unsigned long lastChange = 0;

  bool reading = digitalRead(MARK_PIN);
  if (reading != lastReading) {
    lastChange = millis();
    lastReading = reading;
  }

  // Reading has been steady long enough and differs from the accepted state
  if ((millis() - lastChange) > MARK_DEBOUNCE_MS && reading != stableState) {
    stableState = reading;
    if (stableState == LOW) {            // pressed (falling edge only)
      markCount++;
      Serial.printf("%.3f  MARK  %u\n", millis() / 1000.0, (unsigned int)markCount);
      neopixelWrite(21, 255, 255, 255);  // white flash as confirmation
      markFlashUntil = millis() + MARK_FLASH_MS;
    }
  }

  // End the flash and put the LED back to the logger-state color
  if (markFlashUntil && millis() > markFlashUntil) {
    markFlashUntil = 0;
    neopixelWrite(21, logger.logger ? BLUE : OFF);
  }
}

typedef struct ESPNOWData {
  float boost_volts, boost_mBar, IAT_volts, Oil_pres_kPa, aux_volts;
} struct_message;

struct_message ESPNOWData;

// Task Handles
TaskHandle_t CANReaderTask;
TaskHandle_t SensorTask;

float get_tmap_temp(float v_out) {
    if (v_out <= 0.1f || v_out >= 4.9f) return -999.0f; // Fail bounds

    // Bosch MG1 DME internal E96 pull-up resistor (2.21 kOhm)
    const float R_PULLUP = 2210.0f;
    float R_ntc = (R_PULLUP * v_out) / (5.0f - v_out);

    // Steinhart-Hart coefficients fitted to Bosch PST 4 (13628637900) table
    const float A = 1.30335e-3f;
    const float B = 2.58835e-4f;
    const float C = 1.69390e-7f;

    float lnR = log(R_ntc);
    float inv_T = A + (B * lnR) + (C * lnR * lnR * lnR);

    return (1.0f / inv_T) - 273.15f;
}

float get_tmap_boost_mbar(float v_map) {
    if (v_map <= 0.35f || v_map >= 4.70f) return -999.0f; // Sensor fault bounds

    // Bosch 2.5-bar linear transfer function (200 mBar @ 0.40V, 2500 mBar @ 4.65V)
    float map_mbar = (v_map * 541.1765f) - 16.4706f;

    return map_mbar - CANdata.ambient_mBar;
}

void OnDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len != sizeof(ESPNOWData)) {
    Serial.printf("Bad packet size: got %d, expected %d\n", len, sizeof(ESPNOWData));
    return;
  }
  portENTER_CRITICAL(&dataMux);
  memcpy(&ESPNOWData, data, sizeof(ESPNOWData));
  newESPNOWData = true;
  portEXIT_CRITICAL(&dataMux);
  neopixelWrite(21, BLUE);
}

// One short line per frame: time, ID, DLC, hex bytes
static void printFrame(const twai_message_t &m) {
  char line[80];
  int n = snprintf(line, sizeof(line), "%.3f  %03X  %d ",
                   millis() / 1000.0, (unsigned int)m.identifier, m.data_length_code);
  for (int i = 0; i < m.data_length_code && i < 8; i++) {
    n += snprintf(line + n, sizeof(line) - n, " %02X", m.data[i]);
  }
  line[n++] = '\n';
  Serial.write((const uint8_t *)line, n);
}

void setup() {
  neopixelWrite(21, OFF);
  GPIO_OUTPUT_SET(GPIO_NUM_7, 1);
  GPIO_OUTPUT_SET(GPIO_NUM_10, 1);

  // Marker button: GPIO 5 = ground leg, GPIO 6 = input with pullup
  pinMode(MARK_GND_PIN, OUTPUT);
  digitalWrite(MARK_GND_PIN, LOW);
  pinMode(MARK_PIN, INPUT_PULLUP);

  Serial.begin(115200);

  
  // delay(800);
  Serial.println("Serial on");
  Serial.printf("log Rate set to: %d ms\n", settings.logRate);
  CAN_start(2);
  Serial.println("CAN started");
  // neopixelWrite(21, BLUE);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE); // Pick your channel
  esp_wifi_set_promiscuous(false);
  WiFi.disconnect();
  Serial.print("Receiver MAC: ");
  Serial.println(WiFi.macAddress()); // This returns a String, e.g. "34:B7:DA:59:0A:E4"
  delay(100);

  if (esp_now_init() == ESP_OK) 
    Serial.println("ESP-NOW Initilized");
  esp_now_register_recv_cb(OnDataRecv);

  esp_now_peer_info_t broadcastPeer = {};
  memset(broadcastPeer.peer_addr, 0xFF, 6);
  broadcastPeer.channel = 0;
  broadcastPeer.encrypt = false;

if (!esp_now_is_peer_exist(broadcastPeer.peer_addr)) {
  if (esp_now_add_peer(&broadcastPeer) == ESP_OK) {
    Serial.println("Broadcast peer added");
  } else {
    Serial.println("Failed to add broadcast peer");
  }
}
  
  WiFi.macAddress(macAddr);
}

void loop() {
  bool gotFrame = false;

  checkMarkButton();
  
  if (newESPNOWData) {
    struct_message localCopy;
    portENTER_CRITICAL(&dataMux);
    localCopy = ESPNOWData;
    newESPNOWData = false;
    portEXIT_CRITICAL(&dataMux);

    // CANdata.boost = (localCopy.boost_mBar - CANdata.ambient_mBar) * 0.014504f - 0.2f;
    CANdata.boost = get_tmap_boost_mbar(localCopy.boost_volts) * 0.014504f - 0.2f; // Convert mBar to PSI and apply offset
    CANdata.IAT = get_tmap_temp(localCopy.IAT_volts);
    CANdata.Oil_pressure = localCopy.Oil_pres_kPa;
    CANdata.aux_volts = localCopy.aux_volts;
  }

  int input = handleSerialCommands();
  
  if (input == -1) {
    // Spacebar pressed: Toggle entire logging engine state
    logger.logger = !logger.logger;
    Serial.printf("Logger %s\n", logger.logger ? "On" : "Off");
    neopixelWrite(21, logger.logger ? BLUE : OFF);
  }
  else if (input == -2) {
    // Asterisk pressed: Toggle between single frame filtering and absolute logging dump
    logger.ID_all = !logger.ID_all;
    Serial.printf("Log All IDs: %s\n", logger.ID_all ? "ENABLED" : "DISABLED");
  }
  else if (input > 0) {
    // Valid 3-nibble Hex ID returned: Force a specific focus frame
    logger.ID = input;
    logger.ID_all = false; 
  }


  twai_message_t message;
  if (twai_receive(&message, pdMS_TO_TICKS(1)) == ESP_OK) {
    gotFrame = true;
    uint8_t payload[8];
    uint8_t len = message.data_length_code;
    memcpy(payload, message.data, len);
    CANUpdate(message.identifier, payload, len, message.extd, CANdata);
    setAlerts(CANdata, alerts, settings);
    static unsigned long lastCANTime = 0;
    lastCANTime = millis(); 
  }
  /// Logging all IDs: every frame, no throttle (native USB + file capture can keep up)
  if (logger.logger && logger.ID_all && !frameData && gotFrame) {
    printFrame(message);
  }
  /// Logging a single ID: print every time it's received
  else if (logger.logger && message.identifier == logger.ID && !logger.ID_all && !frameData && gotFrame) {
    printFrame(message);
  }
  else if (frameData) {
  int numFrames = logFrames.Frames.size();
  for (int i = 0; i < numFrames; i++) {
    if (logFrames.Frames[i] == message.identifier) {
      int startByte = logFrames.startByte[i];
      if (logFrames.size[i] == 16) {
        uint16_t data = message.data[startByte + 1] << 8 | message.data[startByte];
        logFrames.data[i] = logFrames.mask[i] ? data & 0x0FFF : data;
      } else {
        logFrames.data[i] = message.data[startByte];
      }
    }
  }
  if (millis() - timer2 > settings.logRate) {
    timer2 = millis();
    if (!header) {
      Serial.print("Time  ");
      for (int i = 0; i < numFrames; i++) {
        Serial.printf("0x%X-%d  ", logFrames.Frames[i], logFrames.startByte[i]);
      }
      Serial.println("MAP  IAT  RPM  Thr  Torque_E  Torque_G");
      header = true;
    }
    double timestamp = millis() / 1000.0;
    Serial.printf("%.3f  ", timestamp);
    for (int i = 0; i < numFrames; i++) Serial.printf("%d  ", logFrames.data[i]);
    Serial.printf("%.2f  %.2f  %d  %d  %d  %d\n", CANdata.boost, CANdata.IAT, CANdata.rpm, CANdata.throttle, CANdata.torque_E, CANdata.torque_G);
    }
  }
      
}