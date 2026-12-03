// ============================================================================
// REFERENCE COPY - Arduino Mega version (USB serial to PC).
// The active sketch is mouse_movement.ino (ESP32 glove over ESP-NOW).
// ============================================================================
#include <Arduino.h>
// This demo explores two reports (SH2_ARVR_STABILIZED_RV and SH2_GYRO_INTEGRATED_RV) both can be used to give 
// quartenion and euler (yaw, pitch roll) angles.  Toggle the FAST_MODE define to see other report.  
// Note sensorValue.status gives calibration accuracy (which improves over time)
#include <Adafruit_BNO08x.h>

// For SPI mode, we need a CS pin
#define BNO08X_CS 10
#define BNO08X_INT 9

// ---------------- Fingertip contact switches (Arduino Mega) ----------------
// Each switch connects a finger pad to GND (the thumb pad is wired to GND).
// Pins use INPUT_PULLUP, so LOW = finger touching thumb = PRESSED.
// Pins 22-25 are plain digital pins on the Mega's end header. They avoid
// I2C (20/21), SPI (50-53) and Serial (0/1).
const int NUM_FINGERS = 4;
const int fingerPins[NUM_FINGERS] = {22, 23, 24, 25};
const char* fingerNames[NUM_FINGERS] = {"Index", "Middle", "Ring", "Pinky"};

const unsigned long DEBOUNCE_MS = 25;
bool fingerState[NUM_FINGERS];          // debounced state, true = pressed
bool fingerLastReading[NUM_FINGERS];
unsigned long fingerLastChange[NUM_FINGERS];

// #define FAST_MODE

// For SPI mode, we also need a RESET 
//#define BNO08X_RESET 5
// but not for I2C or UART
#define BNO08X_RESET -1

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

void setup(void) {

  Serial.begin(115200);
  while (!Serial) delay(10);     // will pause Zero, Leonardo, etc until serial console opens

  Serial.println("Adafruit BNO08x test!");

  // Try to initialize!
  if (!bno08x.begin_I2C()) {
  //if (!bno08x.begin_UART(&Serial1)) {  // Requires a device with > 300 byte UART buffer!
  //if (!bno08x.begin_SPI(BNO08X_CS, BNO08X_INT)) {
    Serial.println("Failed to find BNO08x chip");
    while (1) { delay(10); }
  }
  Serial.println("BNO08x Found!");

  for (int i = 0; i < NUM_FINGERS; i++) {
    pinMode(fingerPins[i], INPUT_PULLUP);
    fingerState[i] = fingerLastReading[i] = false;
    fingerLastChange[i] = 0;
  }

  setReports(reportType, reportIntervalUs);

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
    static long last = 0;
    long now = micros();
    // Serial.print(now - last);             Serial.print("\t");
    last = now;
    // Serial.print(sensorValue.status);     Serial.print("\t");  // This is accuracy in the range of 0 to 3
    // Serial.print(ypr.yaw);                Serial.print("\t");
    // Serial.print(ypr.pitch);              Serial.print("\t");
    // Serial.println(ypr.roll);

    
    // Output: yaw,pitch,index,middle,ring,pinky   (finger: 1 = pressed, 0 = released)
    // Because of how the BNO is mounted on the glove, the sensor's ROLL axis is
    // the hand's pitch (tilt up/down), so we send ypr.roll as "pitch".
    Serial.print(ypr.yaw);
    Serial.print(",");
    Serial.print(ypr.roll);
    for (int i = 0; i < NUM_FINGERS; i++) {
      Serial.print(",");
      Serial.print(fingerState[i] ? 1 : 0);
    }
    Serial.println();

  }

}
