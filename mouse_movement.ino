// ============================================================================
// PowerGlove - ESP32 glove sender (ESP-NOW).
// Reads the BNO085 orientation + 4 fingertip switches and sends them over
// ESP-NOW to the receiver ESP32 plugged into the computer
// (esp_now_receiver.ino), which forwards each line to mouseControl.py over
// USB serial. The original Arduino Mega (USB serial) version is kept in
// mouse_movement_mega.ino for reference.
//
// Board in Arduino IDE: "ESP32 Dev Module" (install the "esp32" boards package
// by Espressif). Library: "Adafruit BNO08x".
//
// This glove ESP32's MAC:    a0:b7:65:22:ff:94
// Receiver ESP32's MAC:      a0:b7:65:1a:7c:30  (RECEIVER_MAC below)
// No Wi-Fi network or router is used; the two boards talk directly.
//
// Packet / serial line format (same as the Mega version):
//   yaw,pitch,index,middle,ring,pinky      (finger: 1 = pressed, 0 = released)
// The same line is also printed to USB Serial, so the glove can still be
// plugged straight into the PC for debugging.
// ============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Adafruit_BNO08x.h>
#include "hand_mode.h"   // Robotic hand mode

// ---------------- ESP-NOW settings ----------------
uint8_t RECEIVER_MAC[6] = {0xA0, 0xB7, 0x65, 0x1A, 0x7C, 0x30};
const uint8_t ESPNOW_CHANNEL = 1;   // must match ESPNOW_CHANNEL in esp_now_receiver.ino

// ---------------- BNO085 wiring ----------------
// I2C (default): SDA = GPIO 21, SCL = GPIO 22, plus 3.3V and GND.
// Note: the BNO08x's I2C can be flaky on the original ESP32. If you see
// "Failed to find BNO08x chip" or random resets, switch to SPI by
// uncommenting USE_SPI and wiring: SCK=18, MISO(SDA/MISO)=19, MOSI(DI)=23,
// CS=5, INT=4, RST=16, and tie the BNO's PS0 and PS1 pins to 3.3V.
// #define USE_SPI

#ifdef USE_SPI
  #define BNO08X_CS    5
  #define BNO08X_INT   4
  #define BNO08X_RESET 16
#else
  #define BNO08X_RESET -1
#endif

// ---------------- Fingertip contact switches ----------------
// Each switch connects a finger pad to GND (the thumb pad is wired to GND).
// Pins use INPUT_PULLUP, so LOW = finger touching thumb = PRESSED.
// GPIO 32, 33, 25, 26 have internal pull-ups and avoid the ESP32's boot
// strapping pins (0, 2, 5, 12, 15), the flash pins (6-11), the input-only
// pins without pull-ups (34-39), I2C (21/22) and the SPI pins above.
const int NUM_FINGERS = 4;
const int fingerPins[NUM_FINGERS] = {32, 33, 25, 26};
const char* fingerNames[NUM_FINGERS] = {"Index", "Middle", "Ring", "Pinky"};

const unsigned long DEBOUNCE_MS = 25;
bool fingerState[NUM_FINGERS];          // debounced state, true = pressed
bool fingerLastReading[NUM_FINGERS];
unsigned long fingerLastChange[NUM_FINGERS];

// #define FAST_MODE

struct euler_t {
  float yaw;
  float pitch;
  float roll;
} ypr;

Adafruit_BNO08x  bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

#ifdef FAST_MODE
  // Top frequency is reported to be 1000Hz (but freq is somewhat variable)
  sh2_SensorId_t reportType = SH2_GYRO_INTEGRATED_RV;
  long reportIntervalUs = 2000;
#else
  // Top frequency is about 250Hz but this report is more accurate
  sh2_SensorId_t reportType = SH2_ARVR_STABILIZED_RV;
  long reportIntervalUs = 5000;
#endif

void setReports(sh2_SensorId_t reportType, long report_interval) {
  Serial.println("Setting desired reports");
  if (! bno08x.enableReport(reportType, report_interval)) {
    Serial.println("Could not enable stabilized remote vector");
  }
}

void setupEspNow() {
  // ESP-NOW runs on the Wi-Fi radio, but no network connection is made.
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  Serial.print("Glove MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (1) { delay(10); }
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, RECEIVER_MAC, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add receiver as ESP-NOW peer");
    while (1) { delay(10); }
  }
  Serial.println("ESP-NOW ready, sending to receiver");
}

void setup(void) {

  Serial.begin(115200);
  initModeButton();   // BOOT button switches glove/hand mode
  delay(500);

  Serial.println("PowerGlove ESP32 starting");

  for (int i = 0; i < NUM_FINGERS; i++) {
    pinMode(fingerPins[i], INPUT_PULLUP);
    fingerState[i] = fingerLastReading[i] = false;
    fingerLastChange[i] = 0;
  }

  // Try to initialize!
#ifdef USE_SPI
  if (!bno08x.begin_SPI(BNO08X_CS, BNO08X_INT)) {
#else
  if (!bno08x.begin_I2C()) {
#endif
    Serial.println("Failed to find BNO08x chip");
    while (1) { delay(10); }
  }
  Serial.println("BNO08x Found!");

  setReports(reportType, reportIntervalUs);

  setupEspNow();

  Serial.println("Reading events");
  delay(100);
}

void quaternionToEuler(float qr, float qi, float qj, float qk, euler_t* ypr, bool degrees = false) {

    float sqr = sq(qr);
    float sqi = sq(qi);
    float sqj = sq(qj);
    float sqk = sq(qk);

    ypr->yaw = atan2(2.0 * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr));
    ypr->pitch = asin(-2.0 * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr));
    ypr->roll = atan2(2.0 * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr));

    if (degrees) {
      ypr->yaw *= RAD_TO_DEG;
      ypr->pitch *= RAD_TO_DEG;
      ypr->roll *= RAD_TO_DEG;
    }
}

void quaternionToEulerRV(sh2_RotationVectorWAcc_t* rotational_vector, euler_t* ypr, bool degrees = false) {
    quaternionToEuler(rotational_vector->real, rotational_vector->i, rotational_vector->j, rotational_vector->k, ypr, degrees);
}

void quaternionToEulerGI(sh2_GyroIntegratedRV_t* rotational_vector, euler_t* ypr, bool degrees = false) {
    quaternionToEuler(rotational_vector->real, rotational_vector->i, rotational_vector->j, rotational_vector->k, ypr, degrees);
}

// Debounce all fingertip switches. Called every loop so presses are caught
// even between IMU reports.
void updateFingers() {
  unsigned long now = millis();
  for (int i = 0; i < NUM_FINGERS; i++) {
    bool reading = (digitalRead(fingerPins[i]) == LOW);   // LOW = touching thumb
    if (reading != fingerLastReading[i]) {
      fingerLastChange[i] = now;
      fingerLastReading[i] = reading;
    }
    if (now - fingerLastChange[i] > DEBOUNCE_MS && reading != fingerState[i]) {
      fingerState[i] = reading;
    }
  }
}

void loop() {

  checkMode();   // BOOT button switches glove/hand mode
  if (handMode) {
    handLoop();
    return;
  }

  updateFingers();

  if (bno08x.wasReset()) {
    Serial.print("sensor was reset ");
    setReports(reportType, reportIntervalUs);
  }

  if (bno08x.getSensorEvent(&sensorValue)) {
    // in this demo only one report type will be received depending on FAST_MODE define (above)
    switch (sensorValue.sensorId) {
      case SH2_ARVR_STABILIZED_RV:
        quaternionToEulerRV(&sensorValue.un.arvrStabilizedRV, &ypr, true);
        break;
      case SH2_GYRO_INTEGRATED_RV:
        // faster (more noise?)
        quaternionToEulerGI(&sensorValue.un.gyroIntegratedRV, &ypr, true);
        break;
    }

    // Output: yaw,pitch,index,middle,ring,pinky   (finger: 1 = pressed, 0 = released)
    // Because of how the BNO is mounted on the glove, the sensor's ROLL axis is
    // the hand's pitch (tilt up/down), so we send ypr.roll as "pitch".
    char line[64];
    snprintf(line, sizeof(line), "%.2f,%.2f,%d,%d,%d,%d",
             ypr.yaw, ypr.roll,
             fingerState[0] ? 1 : 0, fingerState[1] ? 1 : 0,
             fingerState[2] ? 1 : 0, fingerState[3] ? 1 : 0);

    Serial.println(line);

    // Fire-and-forget: if a packet is lost, the next one (5 ms later) replaces it.
    esp_now_send(RECEIVER_MAC, (const uint8_t*)line, strlen(line));
  }

}
