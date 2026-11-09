/*
  pulse_digital.ino --> Serial stream for pulse_art_digital.py
  Prints exactly one IR value per line, once per new sensor sample.
  Effective sample rate = 400 / 4 = 100 Hz.

  Wiring: VIN -> 5V, GND -> GND, SDA -> A4, SCL -> A5
*/

#include <Wire.h>
#include "MAX30105.h"

MAX30105 sensor;

void setup() {
  Serial.begin(115200);

  if (!sensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found");
    while (1);
  }

  // brightness, sample average, LED mode (2 = red+IR), sample rate, pulse width, ADC range
  sensor.setup(0x1F, 4, 2, 400, 411, 4096);
}

void loop() {
  sensor.check();                      // pull new samples from the sensor FIFO
  while (sensor.available()) {
    Serial.println(sensor.getFIFOIR());
    sensor.nextSample();
  }
}