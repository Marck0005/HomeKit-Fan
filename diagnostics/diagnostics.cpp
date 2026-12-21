// RF diagnostic firmware (ESP32-C3 + CC1101). It does not touch the saved
// recordings or the HomeKit pairing.
//
//   i                    CC1101 status and registers
//   l                    dump the recordings saved in LittleFS
//   e                    find the exact frequency (433.0-434.8), 8 s
//   E                    scan 300-348 and 387-464 MHz, 20 s
//   f433.92              set the frequency (MHz)
//   m0 / m1              demodulate OOK / 2-FSK
//   c3000                capture 3000 ms without any filtering (edges and RSSI)
//   x<rep> <p1> <-p2>..  transmit a frame, then listen for 1500 ms

#include <Arduino.h>
#include <SPI.h>
#include <LittleFS.h>
#include <RadioLib.h>

const int PIN_SCK = 4, PIN_MISO = 5, PIN_MOSI = 6;
const int PIN_CS = 10, PIN_GDO0 = 2, PIN_GDO2 = 3;

CC1101 radio = new Module(PIN_CS, PIN_GDO0, RADIOLIB_NC, PIN_GDO2);
float frequencyMhz = 433.92;
bool useFsk = false;
bool radioOk = false;

const int MAX_EDGES = 30000;
volatile uint32_t edges[MAX_EDGES];  // micros << 1 | level after the edge
volatile int edgeCount = 0;
const uint32_t RSSI_STEP_US = 250;
const int MAX_RSSI_SAMPLES = 24000;
int8_t rssiSamples[MAX_RSSI_SAMPLES];

void IRAM_ATTR onEdge() {
  int n = edgeCount;
  if (n >= MAX_EDGES) return;
  edges[n] = (micros() << 1) | (digitalRead(PIN_GDO0) ? 1 : 0);
  edgeCount = n + 1;
}

bool check(int16_t state, const char* step) {
  if (state == RADIOLIB_ERR_NONE) return true;
  Serial.printf("ERROR %s: %d\n", step, state);
  return false;
}

bool configureRadio(uint32_t bandwidth = 270000) {
  radio.clearGdo0Action();
  // RadioLib remembers promiscuous mode after begin(): turn it off first
  if (radioOk) radio.setPromiscuousMode(false);
  ConfigFSK_t config;
  config.frequency = (uint32_t)(frequencyMhz * 1000000.0);
  config.bitRate = 5000;
  config.frequencyDeviation = 47600;
  config.receiverBandwidth = bandwidth;
  radioOk = check(radio.begin(config), "begin");
  if (radioOk && !useFsk) radioOk = check(radio.setOOK(true), "setOOK");
  if (radioOk) radioOk = check(radio.setPromiscuousMode(true), "promiscuous");
  return radioOk;
}

void printInfo() {
  Serial.printf("chip 0x%02X, %.3f MHz, %s\n", radio.getChipVersion(), frequencyMhz,
                useFsk ? "FSK" : "OOK");
  uint8_t pa[8] = {0};
  radio.SPIreadRegisterBurst(RADIOLIB_CC1101_REG_PATABLE, 8, pa);
  Serial.printf("PATABLE %02X %02X  FREND0 %02X  MDMCFG2 %02X  PKTCTRL0 %02X  IOCFG0 %02X\n",
                pa[0], pa[1], radio.SPIreadRegister(RADIOLIB_CC1101_REG_FREND0),
                radio.SPIreadRegister(RADIOLIB_CC1101_REG_MDMCFG2),
                radio.SPIreadRegister(RADIOLIB_CC1101_REG_PKTCTRL0),
                radio.SPIreadRegister(RADIOLIB_CC1101_REG_IOCFG0));
}

void dumpRecordings() {
  if (!LittleFS.begin(false)) { Serial.println("LittleFS not mounted"); return; }
  File root = LittleFS.open("/");
  for (File file = root.openNextFile(); file; file = root.openNextFile()) {
    Serial.printf("FILE %s\n", file.name());
    while (file.available()) { Serial.print(file.readStringUntil('\n')); Serial.print(' '); }
    Serial.println();
  }
  Serial.println("END recordings");
}

// Peak-hold sweep; the exact search uses a narrow bandwidth
void sweep(bool wide) {
  float savedMhz = frequencyMhz;
  if (!configureRadio(wide ? 270000 : 58000)) return;
  static int8_t peak[700];
  static float freq[700];
  int n = 0;
  if (wide) {
    for (float f = 300.1; f < 348; f += 0.2) freq[n++] = f;
    for (float f = 387.1; f < 464; f += 0.2) freq[n++] = f;
  } else {
    for (float f = 433.0; f < 434.81; f += 0.05) freq[n++] = f;
  }
  for (int i = 0; i < n; i++) peak[i] = -128;
  Serial.println("SWEEP: hold the button");
  uint32_t start = millis(), duration = wide ? 20000 : 8000;
  int passes = 0;
  while (millis() - start < duration) {
    for (int i = 0; i < n; i++) {
      radio.setFrequency((uint32_t)(freq[i] * 1000000.0));
      radio.receiveDirectAsync();
      delayMicroseconds(1300);
      for (int k = 0; k < 4; k++) {
        float r = radio.getRSSI();
        if (r > peak[i]) peak[i] = (int8_t)r;
        delayMicroseconds(200);
      }
    }
    passes++;
    delay(1);
  }
  Serial.printf("passes %d\n", passes);
  for (int i = 0; i < n; i++) {
    if (!wide || peak[i] > -80) Serial.printf("%.2f:%d ", freq[i], peak[i]);
  }
  Serial.println("\nEND sweep");
  frequencyMhz = savedMhz;
  configureRadio();
}

// Unfiltered capture; t=0 is when reception starts
void capture(uint32_t ms) {
  edgeCount = 0;
  int sampleCount = 0;
  if (!check(radio.receiveDirectAsync(), "receive")) return;
  pinMode(PIN_GDO0, INPUT);
  uint32_t start = micros();
  int initialLevel = digitalRead(PIN_GDO0);
  radio.setGdo0Action(onEdge, CHANGE);
  uint32_t nextSample = start;
  while (micros() - start < ms * 1000 && sampleCount < MAX_RSSI_SAMPLES) {
    if ((int32_t)(micros() - nextSample) < 0) continue;
    nextSample += RSSI_STEP_US;
    rssiSamples[sampleCount++] = (int8_t)radio.getRSSI();
  }
  uint32_t total = micros() - start;
  radio.clearGdo0Action();
  radio.finishReceive();

  int n = edgeCount;
  Serial.printf("CAPTURE %.3f MHz %s, %d edges%s, initial level %d, %d rssi in %lu us\n",
                frequencyMhz, useFsk ? "FSK" : "OOK", n, n >= MAX_EDGES ? " (FULL)" : "",
                initialLevel, sampleCount, (unsigned long)total);
  // Pulses: + was high, - was low
  Serial.print("P ");
  uint32_t previous = start << 1 >> 1;
  for (int i = 0; i < n; i++) {
    uint32_t t = edges[i] >> 1;
    long d = (t - previous) & 0x7FFFFFFF;
    Serial.printf("%ld ", (edges[i] & 1) ? -d : d);
    previous = t;
    if (i % 64 == 63) { Serial.print("\nP "); delay(2); }
  }
  // RSSI: value*repetitions
  Serial.print("\nR ");
  int column = 0;
  for (int i = 0; i < sampleCount;) {
    int j = i;
    while (j < sampleCount && rssiSamples[j] == rssiSamples[i]) j++;
    Serial.printf("%d*%d ", rssiSamples[i], j - i);
    i = j;
    if (++column % 64 == 0) { Serial.print("\nR "); delay(2); }
  }
  Serial.println("\nEND capture");
}

void transmitFrame(const String& args) {
  static int32_t pulses[1200];
  int n = 0, pos = args.indexOf(' ');
  int repeats = constrain(args.substring(0, pos).toInt(), 1, 50);
  while (pos >= 0 && n < 1200) {
    int end = args.indexOf(' ', pos + 1);
    long value = (end < 0 ? args.substring(pos + 1) : args.substring(pos + 1, end)).toInt();
    if (value) pulses[n++] = value;
    pos = end;
  }
  if (!n) { Serial.println("ERROR empty frame"); return; }
  if (!check(radio.transmitDirectAsync(), "transmit")) return;
  digitalWrite(PIN_GDO0, LOW);
  pinMode(PIN_GDO0, OUTPUT);
  delay(2);
  uint8_t stateBefore = radio.SPIreadRegister(RADIOLIB_CC1101_REG_MARCSTATE) & 0x1F;
  uint32_t worstDelay = 0;
  for (int r = 0; r < repeats; r++) {
    uint32_t deadline = micros();
    for (int i = 0; i < n; i++) {
      uint32_t late = micros() - deadline;
      if (late > worstDelay) worstDelay = late;
      digitalWrite(PIN_GDO0, pulses[i] > 0);
      deadline += abs(pulses[i]);
      while ((int32_t)(micros() - deadline) < 0) {}
    }
    digitalWrite(PIN_GDO0, LOW);
  }
  uint8_t stateAfter = radio.SPIreadRegister(RADIOLIB_CC1101_REG_MARCSTATE) & 0x1F;
  pinMode(PIN_GDO0, INPUT);
  radio.finishReceive();
  Serial.printf("TX %d pulses x%d, MARCSTATE %02X/%02X (13=TX), worst delay %lu us\n", n, repeats,
                stateBefore, stateAfter, (unsigned long)worstDelay);
  Serial.flush();
  capture(1500);  // does anything reply?
}

void setup() {
  Serial.setRxBufferSize(16384);
  Serial.begin(115200);
  Serial.setTimeout(500);
  delay(2000);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  configureRadio();
  Serial.println("DIAGNOSTICS READY");
  printInfo();
}

void loop() {
  if (!Serial.available()) { delay(5); return; }
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (!line.length()) return;
  String args = line.substring(1);
  Serial.printf("> %s\n", line.substring(0, 60).c_str());
  switch (line[0]) {
    case 'i': printInfo(); break;
    case 'l': dumpRecordings(); break;
    case 'e': sweep(false); break;
    case 'E': sweep(true); break;
    case 'f': frequencyMhz = args.toFloat(); if (configureRadio()) printInfo(); break;
    case 'm': useFsk = args.toInt() == 1; if (configureRadio()) printInfo(); break;
    case 'c': capture(constrain(args.toInt(), 100, 6000)); break;
    case 'x': transmitFrame(args); break;
    default: Serial.println("Unknown command");
  }
}
