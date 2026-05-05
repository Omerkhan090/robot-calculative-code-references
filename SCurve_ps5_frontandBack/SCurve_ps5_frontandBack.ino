// S-Curve Motion Control using an Arduino Due and ESP32. 
// The Motor Drivers - BTS. 
// The Motor MCU - Arduino Due
// The ESP32 is connected to PS5, and sends over the joystick values via the CAN Communication Protocol.
// Since we aren't using it this year, remove it, and change the Encoder reading method to one suitable for an ESP32. Arduino Due has a slightly different method.
// I haven't modified the frequency of the PWM Signals. It is better to increase the PWM Frequency to ultrasonic range (Above 20,000). This removes the noise coming from the motor. trust me, it gets very irritating :/.
// Plus, change it to a TriWheel Equation, this will also be the base for Odometry. 
// Or, Since you will be doing Sensor Fusion just take the PID Values, and make a different algorithm altogether.  

#include <due_can.h>
#include <Arduino.h>
#include <math.h>

// === Constants ===
#define CAN_RX_ID 0x123
const double MAX_RPM = 150.0; //Change according to the speed that you desire
const unsigned long PID_INTERVAL = 50000;
const double PWM_MAX = 255, PWM_MIN = -255;
const int DEADZONE_PWM = 2, MIN_EFFECTIVE_PWM = 40;
const float rampTime = 0.5; // seconds
const int LUT_SIZE = 70;
float scLUT[LUT_SIZE];

// === Motor Struct ===
struct Motor {
  int dir1, dir2, pwm;
  int encA, encB;
  volatile long position;
  double targetSetpoint, setpoint, inputRPM, outputPWM;
  double Kp, Ki, Kd;
  double integralTerm, prevError;
  float rpm_filtered;
  unsigned long lastMicros;
  bool rampActive;
  unsigned long rampStartMs;
  double rampStartSetpoint;
  double rampTargetSetpoint;
};

// === Motor Pins & Objects ===
Motor motors[4];

void handleEncoder0() {
  bool a = digitalRead(motors[0].encA), b = digitalRead(motors[0].encB);
  motors[0].position += (a == b) ? +1 : -1;
}
void handleEncoder1() {
  bool a = digitalRead(motors[1].encA), b = digitalRead(motors[1].encB);
  motors[1].position += (a == b) ? +1 : -1;
}
void handleEncoder2() {
  bool a = digitalRead(motors[2].encA), b = digitalRead(motors[2].encB);
  motors[2].position += (a == b) ? +1 : -1;
}
void handleEncoder3() {
  bool a = digitalRead(motors[3].encA), b = digitalRead(motors[3].encB);
  motors[3].position += (a == b) ? +1 : -1;
}

void setupMotor(Motor &m, int dir1, int dir2, int pwm, int encA, int encB, void (*isr)()) {
  m.dir1 = dir1; m.dir2 = dir2; m.pwm = pwm;
  m.encA = encA; m.encB = encB;
  pinMode(m.dir1, OUTPUT); pinMode(m.dir2, OUTPUT); pinMode(m.pwm, OUTPUT);
  digitalWrite(m.dir1, LOW); digitalWrite(m.dir2, LOW); analogWrite(m.pwm, 0);
  pinMode(m.encA, INPUT_PULLUP);
  pinMode(m.encB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(m.encA), isr, CHANGE);
  m.Kp = 0.7; m.Ki = 1.7; m.Kd = 0.0;
  m.lastMicros = micros();
  m.rampActive = false;
  m.rampStartSetpoint = 0;
  m.rampTargetSetpoint = 0;
}

void buildLUT() {
  for (int i = 0; i < LUT_SIZE; i++) {
    float t = float(i) / (LUT_SIZE - 1);
    scLUT[i] = 0.5 * (1 - cos(t * PI));
  }
}

void applyMotorPWM(Motor &m, double pwm) {
  if (fabs(pwm) < DEADZONE_PWM) {
    digitalWrite(m.dir1, LOW); digitalWrite(m.dir2, LOW);
    analogWrite(m.pwm, 0);
    return;
  }
  int eff = max((int)fabs(pwm), MIN_EFFECTIVE_PWM);
  if (pwm > 0) {
    digitalWrite(m.dir1, HIGH); digitalWrite(m.dir2, LOW);
  } else {
    digitalWrite(m.dir1, LOW); digitalWrite(m.dir2, HIGH);
  }
  analogWrite(m.pwm, eff);
}

void setup() {
  Serial.begin(115200);
  while (!Serial);

  if (Can0.begin(CAN_BPS_250K)) Serial.println("CAN Initialized");
  else { Serial.println("CAN Init Failed"); while (1); }
  Can0.watchFor();

  setupMotor(motors[0], 23, 22, 13, 24, 25, handleEncoder0);
  setupMotor(motors[1], 27, 26, 10, 28, 29, handleEncoder1);
  setupMotor(motors[2], 30, 31, 7, 33, 32, handleEncoder2);
  setupMotor(motors[3], 34, 35, 6, 37, 36, handleEncoder3);

  buildLUT();
}

void loop() {
  // Read CAN joystick
  if (Can0.available()) {
    CAN_FRAME inc;
    Can0.read(inc);
    if (inc.id == CAN_RX_ID && inc.length >= 4) {
      int16_t ly = (inc.data.bytes[2] << 8) | inc.data.bytes[3];
      double mapped = 0;
      if (abs(ly) > 25) {
        double sign = ly > 0 ? 1 : -1;
        double v = (abs(ly) - 25) / (double)(127 - 25);
        mapped = sign * v * MAX_RPM;
      }

      double targets[4] = {
        mapped,       // A: CW
        -mapped,      // B: CCW
        mapped,       // C: CW
        -mapped       // D: CCW
      };

      for (int i = 0; i < 4; i++) {
        if (motors[i].rampTargetSetpoint != targets[i]) {
          motors[i].rampStartSetpoint = motors[i].setpoint;
          motors[i].rampTargetSetpoint = targets[i];
          motors[i].rampStartMs = millis();
          motors[i].rampActive = true;
        }
      }
    }
  }

  for (int i = 0; i < 4; i++) {
    Motor &m = motors[i];

    if (m.rampActive) {
      unsigned long elapsed = millis() - m.rampStartMs;
      float frac = elapsed / (rampTime * 1000.0f);
      if (frac >= 1.0f) {
        m.setpoint = m.rampTargetSetpoint;
        m.rampActive = false;
      } else {
        int idx = min(int(frac * (LUT_SIZE - 1)), LUT_SIZE - 1);
        m.setpoint = m.rampStartSetpoint + scLUT[idx] * (m.rampTargetSetpoint - m.rampStartSetpoint);
      }
    }

    unsigned long now = micros();
    if (now - m.lastMicros >= PID_INTERVAL) {
      noInterrupts(); long count = m.position; m.position = 0; interrupts();

      float dt = (now - m.lastMicros) * 1e-6f;
      m.lastMicros = now;

      float instRPM = (count / 1300.0f) / dt * 60.0f;
      float alpha = dt / (0.1f + dt);
      m.rpm_filtered = alpha * instRPM + (1 - alpha) * m.rpm_filtered;
      m.inputRPM = m.rpm_filtered;

      double error = m.setpoint - m.inputRPM;
      if (m.outputPWM < PWM_MAX && m.outputPWM > PWM_MIN)
        m.integralTerm += m.Ki * error * dt;
      m.integralTerm = constrain(m.integralTerm, PWM_MIN, PWM_MAX);

      double deriv = (error - m.prevError) / dt;
      m.prevError = error;

      double pwm_out = m.Kp * error + m.integralTerm + m.Kd * deriv;
      if (fabs(pwm_out) > DEADZONE_PWM && fabs(pwm_out) < MIN_EFFECTIVE_PWM)
        pwm_out = (pwm_out > 0 ? 1 : -1) * MIN_EFFECTIVE_PWM;

      m.outputPWM = constrain(pwm_out, PWM_MIN, PWM_MAX);
      applyMotorPWM(m, m.outputPWM);

      Serial.print("M"); Serial.print(i);
      Serial.print(" target:"); Serial.print(m.rampTargetSetpoint);
      Serial.print(" set:"); Serial.print(m.setpoint);
      Serial.print(" in:"); Serial.print(m.inputRPM);
      Serial.print(" pwm:"); Serial.println(m.outputPWM);
    }
  }
}