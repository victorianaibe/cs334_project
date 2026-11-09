#include <Wire.h>
#include <SoftwareWire.h>
#include "MAX30105.h"

#define SDA2 4
#define SCL2 5
#define ADDR 0x57            // both sensors use this, but on separate buses

MAX30105 sensor1;                 // hardware I2C (A4/A5)
SoftwareWire swire(SDA2, SCL2);   // software I2C (D4/D5)

uint32_t ir1 = 0, ir2 = 0;

// ---------- minimal MAX30102 driver for the software bus ----------
void writeReg(uint8_t reg, uint8_t val) {
  swire.beginTransmission(ADDR);
  swire.write(reg);
  swire.write(val);
  swire.endTransmission();
}

uint8_t readReg(uint8_t reg) {
  swire.beginTransmission(ADDR);
  swire.write(reg);
  swire.endTransmission();
  swire.requestFrom((uint8_t)ADDR, (uint8_t)1);
  return swire.read();
}

bool initSensor2() {
  if (readReg(0xFF) != 0x15) return false;   // part ID check

  writeReg(0x09, 0x40);   // reset
  delay(100);
  writeReg(0x08, 0x5F);   // average 4 samples, FIFO rollover on
  writeReg(0x09, 0x03);   // SpO2 mode: red + IR
  writeReg(0x0A, 0x6F);   // 16384 range, 400 sps, 411 us pulse
  writeReg(0x0C, 0x1F);   // red LED current
  writeReg(0x0D, 0x1F);   // IR LED current
  writeReg(0x04, 0);      // clear FIFO pointers
  writeReg(0x05, 0);
  writeReg(0x06, 0);
  return true;
}

// Drains sensor 2's FIFO; puts the newest IR value in 'ir'.
// Returns true if at least one new sample was read.
bool readSensor2(uint32_t &ir) {
  uint8_t wr = readReg(0x04);
  uint8_t rd = readReg(0x06);
  int n = (wr - rd) & 0x1F;
  if (n == 0) return false;

  for (int i = 0; i < n; i++) {
    swire.beginTransmission(ADDR);
    swire.write(0x07);                       // FIFO data register
    swire.endTransmission();
    swire.requestFrom((uint8_t)ADDR, (uint8_t)6);
    swire.read(); swire.read(); swire.read();   // red channel (skipped)
    uint32_t v = (uint32_t)swire.read() << 16;
    v |= (uint32_t)swire.read() << 8;
    v |= swire.read();
    ir = v & 0x3FFFF;                        // 18-bit value
  }
  return true;
}

// ---------- main ----------
void setup() {
  Serial.begin(115200);

  if (!sensor1.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("Sensor 1 not found");
    while (1);
  }
  // brightness, sample avg, LED mode, sample rate, pulse width, ADC range
  sensor1.setup(0x1F, 4, 2, 400, 411, 16384);

  swire.begin();
  if (!initSensor2()) {
    Serial.println("Sensor 2 not found");
    while (1);
  }
}

void loop() {
  readSensor2(ir2);          // keeps ir2 at the latest value

  sensor1.check();
  while (sensor1.available()) {
    ir1 = sensor1.getFIFOIR();
    sensor1.nextSample();
    Serial.print(ir1);
    Serial.print(',');
    Serial.println(ir2);     // one line per sensor-1 sample
  }
}