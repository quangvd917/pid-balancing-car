#include <Wire.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

// ===================== MPU6050 =====================
MPU6050 mpu;

bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3];

// ===================== Motor pins (L298N) =====================
// Left motor
const int ENA = 9;   // PWM
const int IN1 = 8;
const int IN2 = 7;

// Right motor
const int ENB = 10;   // PWM
const int IN3 = 12;
const int IN4 = 13;

// ===================== PID =====================
float Kp = 16.0;
float Ki = 0.0;
float Kd = 0.8;

float setpoint = 0.0;     // upright angle
float angle = 0.0;
float error = 0.0;
float previousError = 0.0;
float integral = 0.0;
float derivative = 0.0;
float pidOutput = 0.0;

// ===================== Timing =====================
unsigned long prevMicros = 0;

// ===================== Limits =====================
const int maxMotorPWM = 255;
const int minMotorPWM = 40;
const int deadMotorPWM = 60;
const float fallAngle = 35.0;      // stop motors if robot falls too far
const float integralLimit = 100.0;

// ===================== Angle correction =====================
// Since your balancing axis is ROLL:
bool invertAngle = false;   // set true if forward tilt gives wrong sign

// ===================== Startup trim =====================
// Adjust this after testing if robot balances slightly off-center
float angleOffset = -6.0;

// ============================================================
void setup() {
  Wire.begin();

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  mpu.initialize();

  if (!mpu.testConnection()) {
    while (1);
  }

  devStatus = mpu.dmpInitialize();

  // Optional: add your own gyro/accel offsets here later if needed
  // mpu.setXGyroOffset(...);
  // mpu.setYGyroOffset(...);
  // mpu.setZGyroOffset(...);
  // mpu.setZAccelOffset(...);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
    while (1);
  }

  delay(1000);
  prevMicros = micros();
}

void loop() {
  if (!dmpReady) return;

  // Read the latest DMP packet
  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    // Use ROLL as balancing angle
    angle = ypr[2] * 180.0 / PI;

    if (invertAngle) {
      angle = -angle;
    }

    angle -= angleOffset;

    // Time step
    unsigned long now = micros();
    float dt = (now - prevMicros) / 1000000.0;
    prevMicros = now;

    // Avoid bad dt values
    if (dt <= 0 || dt > 0.1) return;

    // Safety stop if fallen
    if (abs(angle) > fallAngle) {
      stopMotors();
      integral = 0;
      previousError = 0;
      return;
    }

    // ================= PID =================
    error = setpoint - angle;

    integral += error * dt;
    integral = constrain(integral, -integralLimit, integralLimit);

    derivative = (error - previousError) / dt;

    pidOutput = Kp * error + Ki * integral + Kd * derivative;
    previousError = error;

    int motorPWM;

    if (pidOutput > 0) {
      motorPWM = pidOutput + minMotorPWM;
    } else if (pidOutput < 0) {
      motorPWM = pidOutput - minMotorPWM;
    } else {
      motorPWM = 0;
    }

    motorPWM = constrain(motorPWM, -maxMotorPWM, maxMotorPWM);

    // Drive both motors same direction for balancing
    setMotors(motorPWM, motorPWM);
  }
}

// ===================== Motor control =====================
void setMotors(int leftPWM, int rightPWM) {
  driveMotor(ENA, IN1, IN2, leftPWM);
  driveMotor(ENB, IN3, IN4, rightPWM);
}

void driveMotor(int enPin, int pin1, int pin2, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (abs(pwm) < deadMotorPWM) {
    pwm = 0;
  }
  if (pwm > 0) {
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);
    analogWrite(enPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);
    analogWrite(enPin, -pwm);
  } else {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
    analogWrite(enPin, 0);
  }
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}