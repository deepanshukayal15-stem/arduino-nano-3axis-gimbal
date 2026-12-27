#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
#include <Servo.h>
// ── MPU6050 DMP variables ──────────────────────────────────────────────────
bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;
float ypr[3];
volatile bool mpuInterrupt = false;
void dmpDataReady() {
  mpuInterrupt = true;
}
// ── Hardware ───────────────────────────────────────────────────────────────
#define INTERRUPT_PIN 2
MPU6050 mpu;
Servo servo_yaw;
Servo servo_pitch;
Servo servo_roll;
// ── Calibration ───────────────────────────────────────────────────────────
float yawZero = 0, pitchZero = 0, rollZero = 0;
int
  warmupCount = 0;
bool calibrated = false;
// ── EMA filter alphas (SEPARATE for each axis) ────────────────────────────
// Yaw gets a much lower alpha to suppress gyro drift jitter
#define ALPHA_YAW
0.25f
// ← heavy smoothing on yaw (was 0.25, causing jerk)
#define ALPHA_PITCH 0.25f
#define ALPHA_ROLL 0.25f
  float filteredYaw = 90;
float filteredPitch = 90;
float filteredRoll = 90;
// ── Deadband: ignore tiny movements (degrees) ─────────────────────────────
// Yaw drifts randomly ±1-2°, deadband stops that reaching the servo
#define DEADBAND_YAW
1.0f  // ← key fix for yaw jerk
#define DEADBAND_PITCH 1.0f
#define DEADBAND_ROLL 1.0f
// ── Servo trim ────────────────────────────────────────────────────────────
#define TRIM_YAW
  0
#define TRIM_PITCH 0
#define TRIM_ROLL 0
// ── Motion ranges ─────────────────────────────────────────────────────────
#define YAW_RANGE
  90
#define PITCH_RANGE 45
#define ROLL_RANGE 45
  // ── Last stable yaw (used for deadband hold) ──────────────────────────────
  float lastYaw = 0;
float lastPitch = 0;
float lastRoll = 0;
// ─────────────────────────────────────────────────────────────────────────
inline int clampServo(int v) {
  return max(0, min(180, v));
}
int angleToServo(float angle, int range, bool invert = false) {
  float mapped = 90.0f + (invert ? -1.0f : 1.0f) * (angle / range) * 90.0f;
  return clampServo((int)mapped);
}
// Apply deadband — if movement is smaller than threshold, use last value
float applyDeadband(float current, float &last, float threshold) {
  if (abs(current - last) > threshold) {
    last = current;
  }
  return last;
}
// ─────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  mpu.initialize();
  pinMode(INTERRUPT_PIN, INPUT);
  devStatus = mpu.dmpInitialize();
  mpu.setXGyroOffset(12);
  mpu.setYGyroOffset(-45);
  mpu.setZGyroOffset(78);
  mpu.setZAccelOffset(1680);
  if (devStatus == 0) {
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    mpu.setDMPEnabled(true);
    attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
    Serial.println(F("DMP ready. Keep gimbal STILL for calibration..."));
  } else {
    Serial.print(F("DMP init failed, code "));
    Serial.println(devStatus);
  }
  servo_yaw.attach(6);
  servo_pitch.attach(3);
  servo_roll.attach(5);
  servo_yaw.write(90);
  servo_pitch.write(90);
  servo_roll.write(90);
}
// ─────────────────────────────────────────────────────────────────────────
void loop() {
  if (!dmpReady) return;
  if (!readMPU6050()) return;
  // ── Warm-up calibration ───────────────────────────────────────────────
  if (!calibrated) {
    warmupCount++;
    yawZero += (ypr[0] - yawZero)
               * 0.05f;
    pitchZero += (ypr[1] - pitchZero) * 0.05f;
    rollZero += (ypr[2] - rollZero) * 0.05f;
    if (warmupCount >= 300) {
      calibrated = true;
      lastYaw = 0;
      lastPitch = 0;
      lastRoll = 0;
      Serial.println(F("Calibration done! Gimbal active."));
    }
    return;
  }
  // ── Remove zero-point ─────────────────────────────────────────────────
  float yaw = ypr[0] - yawZero;
  float pitch = ypr[1] - pitchZero;
  float roll = ypr[2] - rollZero;
  // ── Apply deadband (critical for yaw stability) ───────────────────────
  yaw = applyDeadband(yaw,
                      lastYaw,
                      DEADBAND_YAW);
  pitch = applyDeadband(pitch, lastPitch, DEADBAND_PITCH);
  roll = applyDeadband(roll, lastRoll, DEADBAND_ROLL);
  // ── EMA filter with separate alphas ──────────────────────────────────
  filteredYaw = ALPHA_YAW
                  * angleToServo(yaw,
                                 YAW_RANGE,
                                 false)
                + (1.0f - ALPHA_YAW)
                    * filteredYaw;
  filteredPitch = ALPHA_PITCH * angleToServo(pitch, PITCH_RANGE, true)
                  + (1.0f - ALPHA_PITCH) * filteredPitch;
  filteredRoll = ALPHA_ROLL * angleToServo(roll, ROLL_RANGE, true)
                 + (1.0f - ALPHA_ROLL) * filteredRoll;
}
return last;
}
// ─────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  mpu.initialize();
  pinMode(INTERRUPT_PIN, INPUT);
  devStatus = mpu.dmpInitialize();
  mpu.setXGyroOffset(12);
  mpu.setYGyroOffset(-45);
  mpu.setZGyroOffset(78);
  mpu.setZAccelOffset(1680);
  if (devStatus == 0) {
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    mpu.setDMPEnabled(true);
    attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
    Serial.println(F("DMP ready. Keep gimbal STILL for calibration..."));
  } else {
    Serial.print(F("DMP init failed, code "));
    Serial.println(devStatus);
  }
  servo_yaw.attach(6);
  servo_pitch.attach(3);
  servo_roll.attach(5);
  servo_yaw.write(90);
  servo_pitch.write(90);
  servo_roll.write(90);
}
// ─────────────────────────────────────────────────────────────────────────
void loop() {
  if (!dmpReady) return;
  if (!readMPU6050()) return;
  // ── Warm-up calibration ───────────────────────────────────────────────
  if (!calibrated) {
    warmupCount++;
    yawZero += (ypr[0] - yawZero)
               * 0.05f;
    pitchZero += (ypr[1] - pitchZero) * 0.05f;
    rollZero += (ypr[2] - rollZero) * 0.05f;
    if (warmupCount >= 300) {
      calibrated = true;
      lastYaw = 0;
      lastPitch = 0;
      lastRoll = 0;
      Serial.println(F("Calibration done! Gimbal active."));
    }
    return;
  }
  // ── Remove zero-point ─────────────────────────────────────────────────
  float yaw = ypr[0] - yawZero;
  float pitch = ypr[1] - pitchZero;
  float roll = ypr[2] - rollZero;
  // ── Apply deadband (critical for yaw stability) ───────────────────────
  yaw = applyDeadband(yaw,
                      lastYaw,
                      DEADBAND_YAW);
  pitch = applyDeadband(pitch, lastPitch, DEADBAND_PITCH);
  roll = applyDeadband(roll, lastRoll, DEADBAND_ROLL);
  // ── EMA filter with separate alphas ──────────────────────────────────
  filteredYaw = ALPHA_YAW
                  * angleToServo(yaw,
                                 YAW_RANGE,
                                 false)
                + (1.0f - ALPHA_YAW)
                    * filteredYaw;
  filteredPitch = ALPHA_PITCH * angleToServo(pitch, PITCH_RANGE, true)
                  + (1.0f - ALPHA_PITCH) * filteredPitch;
  filteredRoll = ALPHA_ROLL * angleToServo(roll, ROLL_RANGE, true)
                 + (1.0f - ALPHA_ROLL) * filteredRoll;
  // ── Write servos ──────────────────────────────────────────────────────
  servo_yaw.write(clampServo((int)filteredYaw
                             + TRIM_YAW));
  servo_pitch.write(clampServo((int)filteredPitch + TRIM_PITCH));
  servo_roll.write(clampServo((int)filteredRoll + TRIM_ROLL));
  // ── Debug (uncomment to tune) ─────────────────────────────────────────
  /*
Serial.print("Y:"); Serial.print(yaw);
Serial.print(" P:"); Serial.print(pitch);
Serial.print(" R:"); Serial.print(roll);
Serial.print(" → SY:"); Serial.print((int)filteredYaw);
Serial.print(" SP:"); Serial.print((int)filteredPitch);
Serial.print(" SR:"); Serial.println((int)filteredRoll);
*/
}
// ── Read one DMP packet ───────────────────────────────────────────────────
bool readMPU6050() {
  if (!mpuInterrupt && fifoCount < packetSize) return false;
  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();
  fifoCount = mpu.getFIFOCount();
  if ((mpuIntStatus & _BV(MPU6050_INTERRUPT_FIFO_OFLOW_BIT)) || fifoCount >= 1024) {
    mpu.resetFIFO();
    Serial.println(F("FIFO overflow — reset"));
    return false;
  }
  if (!(mpuIntStatus & _BV(MPU6050_INTERRUPT_DMP_INT_BIT))) return false;
  // Always read latest packet
  while (fifoCount >= packetSize) {
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;
  }
  mpu.dmpGetQuaternion(&q, fifoBuffer);
  mpu.dmpGetGravity(&gravity, &q);
  mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
  ypr[0] *= 180.0f / M_PI;
  ypr[1] *= 180.0f / M_PI;
  ypr[2] *= 180.0f / M_PI;
  return true;
}