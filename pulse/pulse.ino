// CS334 Project
// The objective of this file is to render the incoming analog signal (pulse)
// and map it digitally to screen. Might need a seperate python file/enviornment 
// to leverage existing function/plotting libraries.
const int signal_pin = A0;
const unsigned long SAMPLE_INTERVAL_US = 4000; // freq = 250Hz
unsigned long last_sample = 0;

void setup() {
  // put your setup code here, to run once:
  // Declare baud rate
  // Setup input analog pin that we will be reading from
    // Need to clarify the input signal bounds (between what mv range?)
  serial.begin(115200); // baud rate
}

void loop() {
  unsigned long now = micros();
  if (now - last_sample >= SAMPLE_INTERVAL_US) {
    last_sample += SAMPLE_INTERVAL_US;
    Serial.println(analogRead(signal_pin))
  }
}
