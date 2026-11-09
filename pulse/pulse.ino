// CS334 Project
// The objective of this file is to render the incoming analog signal (pulse)
// and map it digitally to screen. Might need a seperate python file/enviornment 
// to leverage existing function/plotting libraries and visualize input data.
const int signal_pin = A0;
const unsigned long SAMPLE_INTERVAL_US = 4000; // 250 Hz
unsigned long last_sample = 0;

void setup() {
  Serial.begin(115200);
}

void loop() {
  unsigned long now = micros();
  if (now - last_sample >= SAMPLE_INTERVAL_US) {
    last_sample += SAMPLE_INTERVAL_US;
    Serial.println(analogRead(signal_pin));
  }
}