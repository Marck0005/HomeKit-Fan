// 433 MHz fan -> Apple HomeKit (ESP32-C3 + CC1101)
//
// Serial monitor commands:
//   W          set up Wi-Fi (HomeSpan command)
//   @g name    record a button: off, v1, v2, v3, light
//   @t name    test (transmit) a recorded button
//   @l         list recorded buttons
//   @b name    delete a button

#include <Arduino.h>
#include <SPI.h>
#include <LittleFS.h>
#include <RadioLib.h>
#include <HomeSpan.h>
#include <Preferences.h>

const int PIN_SCK = 4, PIN_MISO = 5, PIN_MOSI = 6;
const int PIN_CS = 10, PIN_GDO0 = 2, PIN_GDO2 = 3;

const float FREQUENCY_MHZ = 434.00;  // measured from the original remote
const int NUM_SPEEDS = 3;

// Remote frame: 32 bits + a trailing 0. The 32 bits are 8 nibbles:
// ID (4), button (2), counter 0-7 and check value (XOR of all of them = 0xA).
// The counter advances on every press; the fan ignores repeated values.
const int FRAME_REPEATS = 5;
const int FRAME_BITS = 33;
const uint32_t SHORT_US = 255, LONG_US = 735, BIT_US = 985;
const uint32_t FRAME_GAP_US = 8360;
const uint32_t BIT_THRESHOLD_US = 480;
const uint8_t FRAME_XOR = 0xA;

const int RSSI_THRESHOLD = -75;

const int MAX_PULSES = 512;
const int MIN_PULSES = 24;
const uint32_t END_GAP_US = 5000;  // silence that ends a captured frame
const uint32_t GLITCH_US = 80;     // shorter pulses are noise
const uint32_t RECORD_TIMEOUT_MS = 20000;

CC1101 radio = new Module(PIN_CS, PIN_GDO0, RADIOLIB_NC, PIN_GDO2);
bool radioOk = false;

// ---------- Capture ----------
// Positive = high level, negative = low level (microseconds)
volatile int32_t pulses[MAX_PULSES];
volatile int pulseCount = 0;
volatile uint32_t lastEdge = 0;
volatile bool frameReady = false;

int32_t previousPulses[MAX_PULSES];
int previousCount = 0;
float maxRssi = -200;
String recordingName = "";  // empty = not recording
uint32_t recordingStart = 0;

void IRAM_ATTR onEdge() {
  uint32_t now = micros();
  uint32_t duration = now - lastEdge;
  lastEdge = now;
  if (frameReady) return;

  if (duration < GLITCH_US) { pulseCount = 0; return; }
  if (duration > END_GAP_US) {
    if (pulseCount >= MIN_PULSES) {
      frameReady = true;
    } else {
      pulseCount = 0;
    }
    return;
  }
  int n = pulseCount;
  pulses[n] = digitalRead(PIN_GDO0) ? -(int32_t)duration : (int32_t)duration;
  pulseCount = n + 1;
  if (n + 1 >= MAX_PULSES) frameReady = true;
}

void resetCapture() {
  maxRssi = -200;
  pulseCount = 0;
  frameReady = false;
}

void stopRecording() {
  radio.clearGdo0Action();
  radio.finishReceive();
  recordingName = "";
}

bool isValidName(const String& name) {
  if (name == "off" || name == "light") return true;
  for (int i = 1; i <= NUM_SPEEDS; i++) {
    if (name == "v" + String(i)) return true;
  }
  return false;
}

String recordingPath(const String& name) { return "/" + name + ".txt"; }

uint8_t xorNibbles(uint32_t value) {
  uint8_t result = 0;
  for (; value; value >>= 4) result ^= value & 0xF;
  return result;
}

// Pulses -> 32 bits. False if it is not a remote frame (noise, other devices)
bool decodeFrame(const int32_t* data, int count, uint32_t& code) {
  uint64_t bits = 0;
  int bitCount = 0;
  for (int i = 0; i < count; i++) {
    if (data[i] <= 0) continue;
    if (++bitCount > FRAME_BITS) return false;
    bits = (bits << 1) | (data[i] > (int32_t)BIT_THRESHOLD_US ? 1 : 0);
  }
  if (bitCount != FRAME_BITS || (bits & 1)) return false;
  code = (uint32_t)(bits >> 1);
  return code != 0 && xorNibbles(code) == FRAME_XOR;
}

// Two similar frames in a row = good signal, not noise
bool matchesPrevious(int count) {
  if (count != previousCount) return false;
  for (int i = 0; i < count; i++) {
    int32_t a = previousPulses[i], b = pulses[i];
    if ((a > 0) != (b > 0)) return false;
    if (abs(a - b) > abs(a) / 4 + 60) return false;
  }
  return true;
}

void saveRecording(int count) {
  File file = LittleFS.open(recordingPath(recordingName), "w");
  if (!file) { Serial.println("Could not open the file"); return; }
  int start = pulses[0] < 0 ? 1 : 0;  // start on a high level
  for (int i = start; i < count; i++) file.printf("%ld\n", (long)pulses[i]);
  file.printf("%ld\n", -(long)FRAME_GAP_US);  // silence between repeats
  file.close();
  Serial.printf("Saved '%s' (%d pulses)\n", recordingName.c_str(), count - start);
}

void processRecording() {
  if (recordingName == "") return;

  if (millis() - recordingStart > RECORD_TIMEOUT_MS) {
    Serial.println("Timed out, nothing was recorded");
    stopRecording();
    return;
  }

  if (pulseCount > 8 && !frameReady) {
    float rssi = radio.getRSSI();
    if (rssi > maxRssi) maxRssi = rssi;
  }

  noInterrupts();
  if (!frameReady && pulseCount >= MIN_PULSES && micros() - lastEdge > END_GAP_US) {
    frameReady = true;
  }
  interrupts();
  if (!frameReady) return;

  int count = pulseCount;
  if (maxRssi >= RSSI_THRESHOLD) {
    uint32_t code;
    if (matchesPrevious(count) && decodeFrame(previousPulses, count, code)) {
      saveRecording(count);
      stopRecording();
      return;
    }
    for (int i = 0; i < count; i++) previousPulses[i] = pulses[i];
    previousCount = count;
  }
  resetCapture();
}

// ---------- Transmission ----------
Preferences preferences;
uint8_t counter = 0;

// Same button code, with the next counter value and its check value
uint32_t nextCode(uint32_t code) {
  counter = (counter + 1) & 7;
  preferences.putUChar("counter", counter);  // avoids repeating it after a restart
  code = (code & 0xFFFFFF00) | (counter << 4);
  return code | (xorNibbles(code) ^ FRAME_XOR);
}

void sendFrame(uint32_t code) {
  uint64_t bits = (uint64_t)code << 1;
  uint32_t deadline = micros();  // absolute deadlines: delays do not add up
  auto hold = [&deadline](int level, uint32_t duration) {
    digitalWrite(PIN_GDO0, level);
    deadline += duration;
    while ((int32_t)(micros() - deadline) < 0) {}
  };
  for (int i = FRAME_BITS - 1; i >= 0; i--) {
    uint32_t highTime = ((bits >> i) & 1) ? LONG_US : SHORT_US;
    hold(HIGH, highTime);
    hold(LOW, i ? BIT_US - highTime : FRAME_GAP_US);
  }
}

bool transmitButton(const String& name) {
  if (!radioOk) return false;
  if (recordingName != "") stopRecording();

  File file = LittleFS.open(recordingPath(name), "r");
  if (!file) {
    Serial.printf("No recording for '%s'\n", name.c_str());
    return false;
  }
  static int32_t recorded[MAX_PULSES + 1];
  int count = 0;
  while (file.available() && count <= MAX_PULSES) {
    long value = file.readStringUntil('\n').toInt();
    if (value != 0) recorded[count++] = value;
  }
  file.close();
  uint32_t code;
  if (!decodeFrame(recorded, count, code)) {
    Serial.printf("The recording of '%s' is not valid, record it again\n", name.c_str());
    return false;
  }

  if (radio.transmitDirectAsync() != RADIOLIB_ERR_NONE) return false;
  digitalWrite(PIN_GDO0, LOW);
  pinMode(PIN_GDO0, OUTPUT);
  delay(2);
  code = nextCode(code);
  for (int i = 0; i < FRAME_REPEATS; i++) sendFrame(code);
  digitalWrite(PIN_GDO0, LOW);
  pinMode(PIN_GDO0, INPUT);
  radio.finishReceive();  // back to idle
  Serial.printf("Transmitted '%s' (%08lX)\n", name.c_str(), (unsigned long)code);
  return true;
}

// ---------- Serial commands ----------
String commandArgument(const char* buf) {
  String argument = String(buf + 1);
  argument.trim();
  return argument;
}

void cmdRecord(const char* buf) {
  String name = commandArgument(buf);
  if (!radioOk || !isValidName(name)) {
    Serial.printf("Usage: @g off | v1..v%d | light (and check the CC1101)\n", NUM_SPEEDS);
    return;
  }
  if (recordingName != "") stopRecording();
  previousCount = 0;
  resetCapture();
  if (radio.receiveDirectAsync() != RADIOLIB_ERR_NONE) return;
  pinMode(PIN_GDO0, INPUT);
  radio.setGdo0Action(onEdge, CHANGE);
  recordingName = name;
  recordingStart = millis();
  Serial.printf("Hold the '%s' button on the remote...\n", name.c_str());
}

void cmdTransmit(const char* buf) {
  String name = commandArgument(buf);
  if (isValidName(name)) transmitButton(name);
}

void cmdList(const char*) {
  File root = LittleFS.open("/");
  for (File file = root.openNextFile(); file; file = root.openNextFile()) {
    Serial.printf("%s (%u bytes)\n", file.name(), (unsigned)file.size());
  }
}

void cmdDelete(const char* buf) {
  String name = commandArgument(buf);
  if (isValidName(name) && LittleFS.remove(recordingPath(name))) Serial.println("Deleted");
}

// ---------- HomeKit ----------
struct CeilingFan : Service::Fan {
  SpanCharacteristic* active;
  SpanCharacteristic* speed;

  CeilingFan() : Service::Fan() {
    active = new Characteristic::Active(0, true);
    speed = new Characteristic::RotationSpeed(1, true);
    speed->setRange(0, NUM_SPEEDS, 1);
  }

  boolean update() override {
    if (!active->getNewVal()) return transmitButton("off");
    int level = speed->getNewVal();
    if (level < 1) level = 1;
    return transmitButton("v" + String(level));
  }
};

// Assumes the remote has a single light button that toggles
struct FanLight : Service::LightBulb {
  SpanCharacteristic* on;

  FanLight() : Service::LightBulb() {
    on = new Characteristic::On(0, true);
  }

  boolean update() override {
    if (on->getNewVal() == on->getVal()) return true;
    return transmitButton("light");
  }
};

void setup() {
  Serial.begin(115200);
  delay(2000);
  if (!LittleFS.begin(true)) Serial.println("Could not mount LittleFS");
  preferences.begin("fan", false);
  counter = preferences.getUChar("counter", 0) & 7;

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  ConfigFSK_t config;
  config.frequency = (uint32_t)(FREQUENCY_MHZ * 1000000.0f);
  config.bitRate = 5000;
  config.frequencyDeviation = 47600;
  config.receiverBandwidth = 270000;
  int16_t state = radio.begin(config);
  if (state == RADIOLIB_ERR_NONE) state = radio.setOOK(true);
  if (state == RADIOLIB_ERR_NONE) state = radio.setPromiscuousMode(true);
  radioOk = state == RADIOLIB_ERR_NONE;
  if (!radioOk) Serial.printf("CC1101 error: %d\n", state);

  homeSpan.begin(Category::Fans, "Fan");

  new SpanAccessory();
  new Service::AccessoryInformation();
  new Characteristic::Identify();
  new CeilingFan();
  new FanLight();

  new SpanUserCommand('g', "<name> - record a button", cmdRecord);
  new SpanUserCommand('t', "<name> - transmit a button", cmdTransmit);
  new SpanUserCommand('l', "- list recordings", cmdList);
  new SpanUserCommand('b', "<name> - delete a recording", cmdDelete);
}

void loop() {
  homeSpan.poll();
  processRecording();
}
