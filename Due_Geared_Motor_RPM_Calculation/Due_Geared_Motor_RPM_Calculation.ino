#define ENCODER_A 10
#define ENCODER_B 11

volatile long pulse_count = 0;
unsigned long last_time = 0;
float rpm = 0;

const int PPR = 325;          // Pulses Per Revolution
const int interval_ms = 100;  // Interval for RPM calculation

// Motor control pins
#define DIR_A 13
#define DIR_B 12
#define PWM    9               // PWM-capable pin on the Due

int pwm_value = 125;           // Default PWM
String inputString = "";       // Input buffer
bool stringComplete = false;   // Input received flag

void handleEncoderA() {
  bool B = digitalRead(ENCODER_B);
  if (B) pulse_count++;
  else pulse_count--;
}

void setup() {
  Serial.begin(115200);
  inputString.reserve(10);  // Reserve memory for input

  // Set analog write resolution for higher PWM fidelity (optional)
  analogWriteResolution(8);  // 8-bit: 0–255. You can use 12-bit (0–4095) if needed

  // Encoder setup
  pinMode(ENCODER_A, INPUT);
  pinMode(ENCODER_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), handleEncoderA, RISING);

  // Motor control setup
  pinMode(DIR_A, OUTPUT);
  pinMode(DIR_B, OUTPUT);
  pinMode(PWM, OUTPUT);

  digitalWrite(DIR_A, HIGH);
  digitalWrite(DIR_B, LOW);
  analogWrite(PWM, pwm_value);

  last_time = millis();

  Serial.println("Enter PWM value (0–255):");
}

void loop() {
  unsigned long now = millis();

  // Serial input handling
  if (stringComplete) {
    int val = inputString.toInt();
    if (val >= 0 && val <= 255) {
      pwm_value = val;
      analogWrite(PWM, pwm_value);
      Serial.print("Updated PWM to: ");
      Serial.println(pwm_value);
    } else {
      Serial.println("Invalid PWM. Enter value between 0–255.");
    }
    inputString = "";
    stringComplete = false;
  }

  // RPM calculation
  if (now - last_time >= interval_ms) {
    noInterrupts();
    long count = pulse_count;
    pulse_count = 0;
    interrupts();

    float revs = (float)count / PPR;
    rpm = revs * (60000.0 / interval_ms);

    Serial.print("RPM: ");
    Serial.println(rpm);

    last_time = now;
  }
}

// Handle serial input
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
