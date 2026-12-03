// ============================================================================
// PowerGlove - ESP32 receiver (plugged into the computer by USB).
// Receives lines from the glove ESP32 (mouse_movement.ino) over ESP-NOW and
// prints each one to USB Serial, where mouseControl.py reads it.
//
// Board in Arduino IDE: "ESP32 Dev Module" (install the "esp32" boards package
// by Espressif). No extra libraries needed.
//
// This receiver ESP32's MAC: a0:b7:65:1a:7c:30
// Glove ESP32's MAC:         a0:b7:65:22:ff:94  (GLOVE_MAC below)
//
// Line format forwarded to the PC:
//   yaw,pitch,index,middle,ring,pinky      (finger: 1 = pressed, 0 = released)
// ============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const uint8_t GLOVE_MAC[6] = {0xA0, 0xB7, 0x65, 0x22, 0xFF, 0x94};
const uint8_t ESPNOW_CHANNEL = 1;   // must match ESPNOW_CHANNEL in mouse_movement.ino

// The callback runs in the Wi-Fi task, so it only copies the packet here and
// loop() does the printing.
volatile bool haveLine = false;
char lineBuf[251];   // ESP-NOW payloads are at most 250 bytes

void handlePacket(const uint8_t* mac, const uint8_t* data, int len) {
  if (memcmp(mac, GLOVE_MAC, 6) != 0) return;   // ignore any other ESP-NOW device
  if (len <= 0) return;
  if (len > 250) len = 250;
  memcpy(lineBuf, data, len);
  lineBuf[len] = '\0';
  haveLine = true;
}

// The receive-callback signature changed in version 3.0 of the ESP32 boards package.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  handlePacket(info->src_addr, data, len);
}
#else
void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
  handlePacket(mac, data, len);
}
#endif

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  Serial.print("PowerGlove receiver MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (1) { delay(10); }
  }
  esp_now_register_recv_cb(onReceive);
  Serial.println("Waiting for glove data over ESP-NOW");
}

void loop() {
  if (haveLine) {
    char out[251];
    noInterrupts();
    strcpy(out, lineBuf);
    haveLine = false;
    interrupts();
    Serial.println(out);
  }
}
