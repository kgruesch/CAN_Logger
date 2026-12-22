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

typedef struct ESPNOWData {
  float boost_volts, boost_mBar, IAT_volts, Oil_pres_kPa, aux_volts;
} struct_message;

struct_message ESPNOWData;

// Task Handles
TaskHandle_t CANReaderTask;
TaskHandle_t SensorTask;

float get_tmap_temp(float v_out) {
    if (v_out <= 0.1 || v_out >= 4.9) return -999.0; // Fail bounds
    
    // Step 1: Get NTC resistance
    float R_ntc = (4700.0 * v_out) / (5.0 - v_out);
    
    // Step 2: Set constants 
    const float T0 = 298.15;        // 25 C in Kelvin
    const float R0 = 2252.0;        // Note the decimal: Force float parsing!
    const float BETA = 3947.0;      
    
    // Step 3: Calc Steinhart-Hart / Beta model
    float steinhart = log(R_ntc / 2252.0f) / BETA; 
    steinhart += 1.0f / T0;
    
    float temp_k = 1.0f / steinhart;
    return temp_k - 273.15f; // Outputs true Celsius cleanly without dropping to zero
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

void setup() {
  neopixelWrite(21, OFF);
  GPIO_OUTPUT_SET(GPIO_NUM_7, 1);
  GPIO_OUTPUT_SET(GPIO_NUM_10, 1);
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
  
  if (newESPNOWData) {
    struct_message localCopy;
    portENTER_CRITICAL(&dataMux);
    localCopy = ESPNOWData;
    newESPNOWData = false;
    portEXIT_CRITICAL(&dataMux);

    localCopy.boost_mBar -= CANdata.ambient_mBar;
    // CANdata.IAT = get_tmap_temp(localCopy.IAT_volts);
    CANdata.IAT = localCopy.IAT_volts;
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
  /// If logging all IDs, throttle printing to not crash terminal
  if (logger.logger && logger.ID_all && !frameData && gotFrame) {
    float calculated_iat_c = get_tmap_temp(ESPNOWData.IAT_volts);
    if (millis() - timer1 > 5) {
      timer1 = millis();
      double time = round(millis() / 10.0) / 100;
      Serial.printf("%.3f  ID: 0x%X  ", time, (unsigned int)message.identifier);
      for (int i = 0; i < 8; i++) {
        Serial.print(i >= message.data_length_code ? " X" : String(message.data[i]));
        Serial.print("  ");
      }
      Serial.printf("%.1f  %.1f  %.2f  %d\n", ESPNOWData.boost_mBar, CANdata.IAT, CANdata.rpm, CANdata.throttle);
    }
  } 
      /// If logging single frame, print every time one is received///////
  else if (logger.logger && message.identifier == logger.ID && !logger.ID_all && !frameData && gotFrame) { 
    double time = round(millis() / 10.0) / 100;
    Serial.printf("%.3f  ID: 0x%X\t", time, (unsigned int)message.identifier);
    for (int i = 0; i < 8; i++) {
      Serial.print(i >= message.data_length_code ? " X" : String(message.data[i]));
      Serial.print("  ");
    }
    Serial.printf("%.1f  %.3f  %.2f  %d\n", ESPNOWData.boost_mBar, CANdata.IAT, ESPNOWData.IAT_volts, CANdata.rpm);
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
    Serial.printf("%.2f  %.2f  %d  %d  %d  %d\n", ESPNOWData.boost_mBar, CANdata.IAT, CANdata.rpm, CANdata.throttle, CANdata.torque_E, CANdata.torque_G);
    }
  }
      
}
  