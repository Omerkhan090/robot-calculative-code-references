// This program is for purely PID Tuning. This should work on an ESP32, but for better accuracy, try using LEDC and the ESP32's inbuilt Timer for Encoder decoding.
//Target RPM is set using the Serial Monitor and the graph is observed using the Serial Plotter.

#define ENCODER_A 26
#define ENCODER_B 27

volatile long pulse_count = 0;
unsigned long last_time = 0;
float rpm = 0;

const int PPR = 325;               // Pulses Per Revolution at output shaft
const int interval_ms = 100;       // Control loop interval

// PID variables
float Kp = 0.0000, Ki = 0.0, Kd = 0.00;
float targetRPM = 200;             // Desired RPM
float integral = 0, lastError = 0;
int pwm_output = 0;

String inputString = "";
bool stringComplete = false;

void IRAM_ATTR handleEncoderA() {
  bool B = digitalRead(ENCODER_B);
  pulse_count += B ? 1 : -1;
}

void setup() {
  Serial.begin(115200);
  inputString.reserve(20);

  // Encoder pins
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), handleEncoderA, RISING);

  // Motor control pins
  pinMode(15, OUTPUT); // DIR_A
  pinMode(4, OUTPUT);  // DIR_B
  pinMode(12, OUTPUT); // PWM

  digitalWrite(15, HIGH); // Assume forward
  digitalWrite(4, LOW);
  analogWrite(12, 0);     // Stop motor

  last_time = millis();
  Serial.println("PID control running. Use serial commands:");
  Serial.println("  S:<value> set target RPM");
  Serial.println("  P:<value>, I:<value>, D:<value> to tune gains");
}

void loop() {
  unsigned long now = millis();

  // Handle serial input
  if (stringComplete) {
    parseSerial(inputString);
    inputString = "";
    stringComplete = false;
  }

  // Run control loop every interval_ms milliseconds
  if (now - last_time >= interval_ms) {
    noInterrupts();
    long count = pulse_count;
    pulse_count = 0;
    interrupts();

    float revs = (float)count / PPR;
    rpm = revs * (60000.0 / interval_ms);

    float error = targetRPM - rpm;
    float dt = (now - last_time) / 1000.0;

    integral += error * dt;
    float derivative = (error - lastError) / dt;

    float output = Kp * error + Ki * integral + Kd * derivative;

    // === TargetRPM == 0 case: stop motor ===
    if (targetRPM == 0) {
      pwm_output = 0;
      analogWrite(12, 0); // Replace with ledcWrite() later
    } else {
      pwm_output = constrain((int)output, 0, 255);
      analogWrite(12, pwm_output);
    }

    Serial.printf("T:%.0f, R:%.1f, PID:%d [Kp:%.5f Ki:%.5f Kd:%.5f]\n",
                  targetRPM, rpm, pwm_output, Kp, Ki, Kd);

    lastError = error;
    last_time = now;
  }
}

// Serial event parser:
void serialEvent() {
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n') {
      stringComplete = true;
    } else {
      inputString += inChar;
    }
  }
}

void parseSerial(String s) {
  s.trim();
  if (s.startsWith("S:")) targetRPM = s.substring(2).toFloat();
  if (s.startsWith("P:")) Kp = s.substring(2).toFloat();
  if (s.startsWith("I:")) Ki = s.substring(2).toFloat();
  if (s.startsWith("D:")) Kd = s.substring(2).toFloat();
}
