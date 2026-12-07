// hand_mode.h

// Press BOOT on the ESP32 to switch between hand and glove mode. LED on = hand mode.

// arm

// Reads the EMG, checks whether the envelope is over threshold, and sends command to squeeze or relax the hand
// Also buzzes the motor when the hand is clenched.

// HC-05 is at 98:D3:51:F6:5B:63, PIN 1234.

// Startup calibration, ROUNDS times: 1 buzz = relax 3 s, 2 buzzes = clench 3 s.
// Then 4 buzzes = done, or 3 buzzes = failed  and it starts over.

#include "BluetoothSerial.h"
#include <Adafruit_DRV2605.h>

const uint8_t EMG_PIN = 34;
const uint8_t ROUNDS = 3;
const float MIN_RATIO = 2.0; //How much larger should the
const float MIN_GAP = 10;
const uint8_t BUZZ = 50;     //calibration buzz strength. Goes 0-127 but it overheats at full force

BluetoothSerial bt;
BTAddress handAddress("98:D3:51:F6:5B:63");
Adafruit_DRV2605 motor;

float baseline;        //value at rest
float envelope;        //envelope += (abs(raw-baseline)-envelope)*0.01)
float high;            //close the hand when envelope goes above this
float low;             //open it again when envelope drops below this
bool closed;           //whether the hand is currently closed
uint32_t lastSampleUs; //when the last sample was taken
uint8_t plotCount;     //plot every Xth sample

static inline void initBluetooth(void) {
  Serial.print("INIT BLUETOOTH");
  bt.setPin("1234");
  bt.begin("arm", true); //true = master
  while (!bt.connect(handAddress)) {
    Serial.println("hand not found, retrying");
  }
  Serial.println("connected to hand");
}

static inline void initMotor(void) {
  Wire1.begin(27,14);
  if (!motor.begin(&Wire1)) {
    Serial.println("motor driver not found");
  }
  motor.useLRA();
  motor.setMode(DRV2605_MODE_REALTIME); //0-127
}

static inline void initEmg(void) {
  baseline = analogRead(EMG_PIN);
  envelope = 0;
  high = 0;
  low = 0;
  closed = false;
  plotCount = 0;
  lastSampleUs = micros();
}

//Waits until 1 ms after the last sample, reads the EMG once
//and updates baseline and envelope
//the sensor wiggles around a middle value, a clench makes the wiggles bigger
//baseline finds the middle: moves 0.1% toward raw each sample (~1 s)
//envelope is how big the wiggles are: moves 1% toward |raw - baseline| (~0.1 s)
static void sample(void) {
  while (micros() - lastSampleUs < 1000) {
    //wait
  }
  lastSampleUs += 1000;

  int raw = analogRead(EMG_PIN);
  baseline += (raw - baseline) * 0.001;
  envelope += (abs(raw - baseline) - envelope) * 0.01;

  plotCount++;
  if (plotCount == 10) { //plot every 10th sample
    plotCount = 0;
    Serial.print("raw:");
    Serial.print(raw);
    Serial.print(",envelope:");
    Serial.print(envelope);
    Serial.print(",high:");
    Serial.print(high);
    Serial.print(",low:");
    Serial.println(low);
  }
}

//Samples for ms milliseconds, returns the average envelope
//without the first skipMs (still reacting)
static float averageEnvelope(uint16_t ms, uint16_t skipMs) {
  float sum = 0;
  for (uint16_t i = 0; i < ms; i++) {
    sample();
    if (i >= skipMs) {
      sum += envelope;
    }
  }
  return sum / (ms - skipMs);
}

//n short buzzes, 0.15 s on and 0.15 s off
//keeps sampling instead of delay() so the 1 ms timing doesn't fall behind
static void buzz(uint8_t n) {
  for (uint8_t b = 0; b < n; b++) {
    motor.setRealtimeValue(BUZZ);
    for (uint8_t i = 0; i < 150; i++) {
      sample();
    }
    motor.setRealtimeValue(0);
    for (uint8_t i = 0; i < 150; i++) {
      sample();
    }
  }
}

//Measures rest and clench ROUNDS times, sets high and low from the averages
//returns false if the clench wasn't clearly above rest
static bool calibrate(void) {
  float rest = 0;
  float squeeze = 0;

  for (uint8_t i = 1; i <= ROUNDS; i++) {
    Serial.println("relax");
    buzz(1);
    float r = averageEnvelope(3000, 1000); //skip 1 s, settling down

    Serial.println("clench");
    buzz(2);
    float s = averageEnvelope(3000, 500);  //skip 0.5 s, reaction time

    Serial.print("round ");
    Serial.print(i);
    Serial.print(": rest=");
    Serial.print(r);
    Serial.print(" clench=");
    Serial.println(s);
    rest += r;
    squeeze += s;
  }
  rest /= ROUNDS;
  squeeze /= ROUNDS;

  //no sensor means rest and clench are both ~0, that must fail too
  if (squeeze < rest * MIN_RATIO || squeeze - rest < MIN_GAP) {
    Serial.println("clench not clear, calibrating again");
    buzz(3);
    return false;
  }

  high = rest + (squeeze - rest) * 0.50; //halfway from rest to clench
  low = rest + (squeeze - rest) * 0.25;  //a quarter of the way
  Serial.print("hig h=");
  Serial.print(high);
  Serial.print(" low =");
  Serial.println(low);
  buzz(4);
  return true;
}

const uint8_t MODE_BUTTON = 0; //BOOT button on the ESP32 board, LOW while pressed
const uint8_t MODE_LED = 2;    //blue LED on the board, on = hand mode

bool handMode = false;   //false = glove mode (their code), true = hand mode
bool calibrated = false; //calibration only runs the first time we go to hand mode

static inline void initModeButton(void) {
  pinMode(MODE_BUTTON, INPUT_PULLUP);
  pinMode(MODE_LED, OUTPUT);
  digitalWrite(MODE_LED, LOW); //start in glove mode
}

//Each press of BOOT switches between glove and hand mode
static void checkMode(void) {
  if (digitalRead(MODE_BUTTON) == HIGH) {
    return; //not pressed
  }
  while (digitalRead(MODE_BUTTON) == LOW) {
    //wait until it's let go
  }
  delay(50); //the contacts bounce for a few ms, wait that out

  handMode = !handMode;
  digitalWrite(MODE_LED, handMode);

  if (handMode) {
    lastSampleUs = micros(); //don't catch up on the samples missed in glove mode
    Serial.println("hand mode");
  }
  else {
    if (calibrated) {
      bt.println("G0");          //open the hand
      closed = false;
      motor.setRealtimeValue(0); //stop the buzz
    }
    Serial.println("glove mode");
  }
}

//was setup(), Serial.begin is gone because their setup already does it
static void handSetup(void) {
  initBluetooth();
  initMotor();
  initEmg();

  while (!calibrate()) {
    //failed, try again
  }
  bt.println("G0");
}

//was loop(), only the first if is new
static void handLoop(void) {
  if (!calibrated) {
    handSetup(); //connect and calibrate only the first time
    calibrated = true;
  }

  sample();

  //two thresholds so the hand doesn't flicker around one value
  if (!closed && envelope > high) {
    closed = true;
    bt.println("G1");
  }
  if (closed && envelope < low) {
    closed = false;
    bt.println("G0");
  }

  //hand answers F<force>, buzz at half of it (full makes the motor hot)
  if (bt.available()) {
    char letter = bt.read();
    if (letter == 'F') {
      motor.setRealtimeValue(bt.parseInt() / 2);
    }
  }
}
