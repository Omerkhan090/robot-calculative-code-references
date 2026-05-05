// This is for Basic Velocity Control of a single Planetary Geared Motor. The Setpoint, or the the target RPM is set using the Serial Monitor. 
//Though just try it first, observe the graph, and check if it needs further tuning.
//The PID Tuning is done looking at the graph from Serial Plotter. Though it shouldnt be necessary, but since it is susceptible to changes, it is better to recheck it. 


// --- Encoder & timing ---
volatile long position = 0;
const unsigned long interval = 50000; // 50 ms
unsigned long lastMicros;

// --- PID state ---
double targetSetpoint = 0, setpoint = 0; // target and ramped
double inputRPM = 0, outputPWM = 0;
double Kp = 0.7, Ki = 1.7, Kd = 0.0;
double integralTerm = 0, prevError = 0;

// --- Filter & PWM logic ---
float rpm_filtered = 0;
const double PWM_MAX = 255, PWM_MIN = -255;
const int DEADZONE_PWM = 2;
const int MIN_EFFECTIVE_PWM = 40;

// --- Motor & encoder pins ---
#define DIR1    36
#define DIR2    40
#define PWM_PIN 7
#define ENC_A   28
#define ENC_B   26

// --- Ramp setup (0.5 s full-scale) ---
const float rampTime = 0.75; // seconds
unsigned long lastRampMs = 0;

void setup() {
  Serial.begin(115200);
  lastMicros = micros();
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), handleEncoderA, CHANGE);
  pinMode(DIR1, OUTPUT); pinMode(DIR2, OUTPUT); pinMode(PWM_PIN, OUTPUT);
  digitalWrite(DIR1, LOW); digitalWrite(DIR2, LOW); analogWrite(PWM_PIN, 0);
}

void loop() {
  // === 1. Ramp setpoint towards target in 0.5 s ===
  unsigned long nowMs = millis();
  if (!lastRampMs) lastRampMs = nowMs;
  float dtSec = (nowMs - lastRampMs) * 0.001f;
  lastRampMs = nowMs;

  float delta = targetSetpoint - setpoint;
  float step = (fabs(delta) / rampTime) * dtSec;
  if (fabs(delta) <= step) setpoint = targetSetpoint;
  else setpoint += (delta > 0 ? step : -step);

  // === 2. PID loop every 50 ms ===
  unsigned long now = micros();
  if (now - lastMicros >= interval) {
    noInterrupts();
    long count = position;
    position = 0;
    interrupts();

    float dt = (now - lastMicros) * 1e-6f;
    float rpm_inst = (count / 1300.0f) / dt * 60.0f;
    float alpha = dt / (0.1f + dt);
    rpm_filtered = alpha * rpm_inst + (1 - alpha) * rpm_filtered;
    inputRPM = rpm_filtered;

    double error = setpoint - inputRPM;
    bool saturated = (outputPWM >= PWM_MAX) || (outputPWM <= PWM_MIN);
    if (!saturated) {
      integralTerm += Ki * error * dt;
      integralTerm = constrain(integralTerm, PWM_MIN, PWM_MAX);
    }
    double derivative = (error - prevError) / dt;
    prevError = error;

    outputPWM = Kp * error + integralTerm + Kd * derivative;
    outputPWM = constrain(outputPWM, PWM_MIN, PWM_MAX);

    applyMotorPWM(outputPWM);

    Serial.print("setpoint:"); Serial.print(setpoint);
    Serial.print(", inputRPM:"); Serial.print(inputRPM);
    Serial.print(", outputPWM:"); Serial.print(outputPWM);
    Serial.print(", Kp:"); Serial.print(Kp);
    Serial.print(", Ki:"); Serial.print(Ki);
    Serial.print(", Kd:"); Serial.println(Kd);

    lastMicros = now;
  }

  handleCommands();
}

void handleEncoderA() {
  bool a = digitalRead(ENC_A), b = digitalRead(ENC_B);
  position += (a == b) ? +1 : -1;
}

void applyMotorPWM(double pwm) {
  if (fabs(pwm) < DEADZONE_PWM) {
    digitalWrite(DIR1, LOW); digitalWrite(DIR2, LOW); // brake
    analogWrite(PWM_PIN, 0);
    return;
  }
  int eff = max((int)fabs(pwm), MIN_EFFECTIVE_PWM);
  if (pwm > 0) {
    digitalWrite(DIR1, HIGH); digitalWrite(DIR2, LOW);
    analogWrite(PWM_PIN, eff);
  } else {
    digitalWrite(DIR1, LOW); digitalWrite(DIR2, HIGH);
    analogWrite(PWM_PIN, eff);
  }
}

void handleCommands() {
  static String cmd = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      cmd.trim();
      if (cmd.startsWith("S ")) targetSetpoint = cmd.substring(2).toFloat();
      else if (cmd.startsWith("P ")) Kp = cmd.substring(2).toFloat();
      else if (cmd.startsWith("I ")) Ki = cmd.substring(2).toFloat();
      else if (cmd.startsWith("D ")) Kd = cmd.substring(2).toFloat();
      cmd = "";
    } else cmd += c;
  }
}
