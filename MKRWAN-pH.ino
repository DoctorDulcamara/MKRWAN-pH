/*
  DFRobot Gravity 7/24 Industrial Analog pH Meter Kit V2 (SEN0169-V2)
  + Arduino MKR WAN 1310 -> The Things Stack (OTAA, EU868)

  WIRING (sensor board's 3-pin Gravity cable)
    Signal (blue)  -> A1
    VCC    (red)   -> VCC  (the 3.3 V pin)
    GND    (black) -> GND
  The board accepts 3.3-5.5 V and outputs 0-3.0 V, so it is safe for the MKR's 3.3 V ADC.

  CALIBRATION (do this before trusting any reading)
    1. Open Serial Monitor at 115200 baud.
    2. Rinse probe, place in pH 7.00 buffer, wait ~1 min, send 'c'.
       Note the averaged mV and put it in NEUTRAL_MV below.
    3. Rinse probe, place in pH 4.00 buffer, wait ~1 min, send 'c'.
       Note the averaged mV and put it in ACID_MV below.
    4. Re-upload. Repeat roughly monthly or after long storage.
  The defaults below are only starting values from the DFRobot library.

  UPLINK PAYLOAD (4 bytes, big-endian, port 1)
    bytes 0-1: pH x 100   (int16)
    bytes 2-3: sensor mV  (uint16)

  TTN payload formatter (Console -> Payload formatters -> Uplink -> Custom JavaScript):
    function decodeUplink(input) {
      var b = input.bytes;
      var ph = ((b[0] << 8) | b[1]);
      if (ph > 32767) ph -= 65536;
      return { data: { ph: ph / 100, sensor_mv: (b[2] << 8) | b[3] } };
    }
*/

#include <MKRWAN.h>
#include "arduino_secrets.h"

LoRaModem modem;

// ---------- Sensor settings ----------
const uint8_t  PH_PIN        = A1;
const float    ADC_MAX       = 4095.0;    // 12-bit
const float    ADC_REF_MV    = 3300.0;    // MKR WAN 1310 ADC reference
const uint8_t  SAMPLES       = 30;

// Two-point calibration values (mV measured in each buffer). EDIT AFTER CALIBRATING.
//float NEUTRAL_MV = 1500.0;   // pH 7.00 buffer
//float ACID_MV    = 2032.44;  // pH 4.00 buffer
float NEUTRAL_MV = 1444.0;   // pH 7.00 buffer
float ACID_MV    = 1886.0;  // pH 4.00 buffer

// ---------- LoRaWAN settings ----------
//const uint32_t SEND_INTERVAL_MS = 10UL * 60UL * 1000UL;  // 10 minutes (keep within fair use)
const uint32_t SEND_INTERVAL_MS = 1UL * 60UL * 1000UL;  // 10 minutes (keep within fair use)

bool joined = false;
uint32_t lastSend = 0;
bool firstSend = true;

// Median-trimmed average of several ADC samples, returned in millivolts
float readMillivolts() {
  uint16_t s[SAMPLES];
  for (uint8_t i = 0; i < SAMPLES; i++) {
    s[i] = analogRead(PH_PIN);
    delay(10);
  }
  // insertion sort
  for (uint8_t i = 1; i < SAMPLES; i++) {
    uint16_t v = s[i];
    int8_t j = i - 1;
    while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
    s[j + 1] = v;
  }
  // drop 5 lowest and 5 highest
  uint32_t sum = 0;
  for (uint8_t i = 5; i < SAMPLES - 5; i++) sum += s[i];
  float avg = (float)sum / (SAMPLES - 10);
  return avg * ADC_REF_MV / ADC_MAX;
}

float phFromMillivolts(float mv) {
  float ph = 7.0 + (mv - NEUTRAL_MV) * (4.0 - 7.0) / (ACID_MV - NEUTRAL_MV);
  if (ph < 0.0) ph = 0.0;
  if (ph > 14.0) ph = 14.0;
  return ph;
}

void calibrationReadout() {
  Serial.println(F("Calibration readout: 10 readings, keep probe in buffer..."));
  float total = 0;
  for (uint8_t i = 0; i < 10; i++) {
    float mv = readMillivolts();
    total += mv;
    Serial.print(F("  mV: ")); Serial.println(mv, 1);
    delay(1000);
  }
  Serial.print(F("AVERAGE mV: ")); Serial.println(total / 10.0, 1);
  Serial.println(F("Enter this as NEUTRAL_MV (pH 7) or ACID_MV (pH 4) and re-upload."));
}

// We need the details below to connect your device to LoRa
// Read arduino secrets
String appEui = APP_EUI;
String appKey = APP_KEY;

bool joinNetwork() {
  Serial.println(F("Joining The Things Stack (OTAA)..."));
  //if (modem.joinOTAA(SECRET_APP_EUI, SECRET_APP_KEY)) {
  if (modem.joinOTAA(APP_EUI, APP_KEY)) {
    Serial.println(F("Joined."));
    modem.setADR(true);
    modem.minPollInterval(60);
    return true;
  }
  Serial.println(F("Join failed. Check gateway coverage and keys. Retrying in 30 s."));
  return false;
}

void sendReading() {
  float mv = readMillivolts();
  float ph = phFromMillivolts(mv);

  int16_t  phScaled = (int16_t)round(ph * 100.0);
  uint16_t mvInt    = (uint16_t)round(mv);

  uint8_t payload[4] = {
    (uint8_t)(phScaled >> 8), (uint8_t)(phScaled & 0xFF),
    (uint8_t)(mvInt >> 8),    (uint8_t)(mvInt & 0xFF)
  };

  Serial.print(F("pH: ")); Serial.print(ph, 2);
  Serial.print(F("  (")); Serial.print(mv, 1); Serial.println(F(" mV)"));

  modem.setPort(1);
  modem.beginPacket();
  modem.write(payload, sizeof(payload));
  int err = modem.endPacket(false);   // unconfirmed uplink

  if (err > 0) {
    Serial.println(F("Uplink sent."));
  } else {
    Serial.print(F("Uplink failed, code ")); Serial.println(err);
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) { }

  analogReadResolution(12);

  if (!modem.begin(EU868)) {
    Serial.println(F("Failed to start LoRa module."));
    while (true) { }
  }
  Serial.print(F("Module firmware: ")); Serial.println(modem.version());
  Serial.print(F("Device EUI: "));      Serial.println(modem.deviceEUI());
  Serial.println(F("Send 'c' at any time for a calibration readout."));
}

void loop() {
  if (Serial.available() && Serial.read() == 'c') {
    calibrationReadout();
  }

  if (!joined) {
    joined = joinNetwork();
    if (!joined) { delay(30000); return; }
  }

  if (firstSend || millis() - lastSend >= SEND_INTERVAL_MS) {
    firstSend = false;
    lastSend = millis();
    sendReading();
  }
  delay(100);
}
