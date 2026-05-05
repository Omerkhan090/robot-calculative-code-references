// S‑Curve + PID control via Serial input. This is for a single Planetary Geared Motor
// The MCU used is the Arduino Due, along with ESP32. 
// The ESP32 is connected to the PS5, and transmits values over through CAN Communication Protocol. 

#include <Arduino.h>

// — Encoder & timing —
volatile long position = 0;
const unsigned long PID_INTERVAL = 50000;
unsigned long lastMicros = 0;

// — PID state —
double targetSetpoint = 0, setpoint = 0;
double inputRPM = 0, outputPWM = 0;
double Kp = 0.7, Ki = 1.7, Kd = 0.0; //note dowwn these values. These are the values i got while tuning. They might've changed, so its better to test it. 
double integralTerm = 0, prevError = 0;

// — Filter & PWM logic —
float rpm_filtered = 0;
const double PWM_MAX = 255, PWM_MIN = -255; 
const int DEADZONE_PWM = 2;
const int MIN_EFFECTIVE_PWM = 40;

//Due Pins for the Motor Driver and Encoder. Change according to the MCU
#define DIR1    36    
#define DIR2    40
#define PWM_PIN 7
#define ENC_A   28
#define ENC_B   26

// — S‑Curve settings —
const float rampTime = 0.5;      // seconds from 0 → full target. increase for slower and smoother start and stop
const int LUT_SIZE = 70;
float scLUT[LUT_SIZE];
bool rampActive = false;
unsigned long rampStartMs = 0;

// — Serial input buffer —
String cmd = "";

// Build cosine-based S‑curve lookup table
void buildLUT(){
  for(int i = 0; i < LUT_SIZE; i++){
    float t = float(i) / (LUT_SIZE - 1);
    scLUT[i] = 0.5 * (1 - cos(t * PI));
  }
}

// Read encoder A signal and adjust position count
void handleEncoderA(){
  bool a = digitalRead(ENC_A), b = digitalRead(ENC_B);
  position += (a == b) ? +1 : -1;
}

// Apply PWM and direction to motor driver
void applyMotorPWM(double pwm){
  if(fabs(pwm) < DEADZONE_PWM){
    digitalWrite(DIR1, LOW);
    digitalWrite(DIR2, LOW);
    analogWrite(PWM_PIN, 0);
    return;
  }
  int eff = max(int(fabs(pwm)), MIN_EFFECTIVE_PWM);
  digitalWrite(DIR1, pwm > 0 ? HIGH : LOW);
  digitalWrite(DIR2, pwm > 0 ? LOW : HIGH);
  analogWrite(PWM_PIN, eff);
}

// Read serial commands: S <RPM>, P <gain>, I <gain>, D <gain>
void handleCommands(){
  while(Serial.available()){
    char c = Serial.read();
    if(c == '\n'){
      cmd.trim();
      if(cmd.startsWith("S ")) targetSetpoint = cmd.substring(2).toFloat();
      else if(cmd.startsWith("P ")) Kp = cmd.substring(2).toFloat();
      else if(cmd.startsWith("I ")) Ki = cmd.substring(2).toFloat();
      else if(cmd.startsWith("D ")) Kd = cmd.substring(2).toFloat();
      rampActive = true;
      rampStartMs = millis();
      cmd = "";
    } else {
      cmd += c;
    }
  }
}

void setup(){
  Serial.begin(115200);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), handleEncoderA, CHANGE);

  pinMode(DIR1, OUTPUT);
  pinMode(DIR2, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);
  digitalWrite(DIR1, LOW);
  digitalWrite(DIR2, LOW);
  analogWrite(PWM_PIN, 0);

  lastMicros = micros();
  buildLUT();
}

void loop(){
  handleCommands();

  // — S‑curve ramp up/down to targetSetpoint
  if(rampActive){
    unsigned long elapsed = millis() - rampStartMs;
    float frac = elapsed / (rampTime * 1000.0f);
    if(frac >= 1.0f){
      setpoint = targetSetpoint;
      rampActive = false;
    } else {
      int idx = min(int(frac * (LUT_SIZE - 1)), LUT_SIZE - 1);
      setpoint = scLUT[idx] * targetSetpoint;
    }
  }

  // — PID update at fixed interval
  unsigned long now = micros();
  if(now - lastMicros >= PID_INTERVAL){
    noInterrupts();
    long pc = position;
    position = 0;
    interrupts();

    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    float rpm_inst = (pc / 1300.0f) / dt * 60.0f;
    float alpha = dt / (0.1f + dt);
    rpm_filtered = alpha * rpm_inst + (1 - alpha) * rpm_filtered;
    inputRPM = rpm_filtered;

    double err = setpoint - inputRPM;
    if(outputPWM > PWM_MIN && outputPWM < PWM_MAX)
      integralTerm += Ki * err * dt;
    integralTerm = constrain(integralTerm, PWM_MIN, PWM_MAX);

    double deriv = (err - prevError) / dt;
    prevError = err;

    double pwm_out = Kp * err + integralTerm + Kd * deriv;

    // Static friction compensation
    if(fabs(pwm_out) > DEADZONE_PWM && fabs(pwm_out) < MIN_EFFECTIVE_PWM)
      pwm_out = (pwm_out > 0 ? 1 : -1) * MIN_EFFECTIVE_PWM;

    outputPWM = constrain(pwm_out, PWM_MIN, PWM_MAX);
    applyMotorPWM(outputPWM);

    // Debug output
    Serial.print("set:");
    Serial.print(setpoint,1);
    Serial.print(" in:");
    Serial.print(inputRPM,1);
    Serial.print(" pwm:");
    Serial.println(int(outputPWM));
  }
}
