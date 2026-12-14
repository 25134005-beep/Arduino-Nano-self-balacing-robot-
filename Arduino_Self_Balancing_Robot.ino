#include <Wire.h>
#include <math.h>

// ==========================================
// 1. KHAI BAO CHAN
// ==========================================

#define MPU_ADDR 0x68

#define PWMA 5
#define AIN1 6
#define AIN2 7

#define PWMB 10
#define BIN1 8
#define BIN2 9

#define LED_PIN 13

const int MOTOR_A_DIR = 1;
const int MOTOR_B_DIR = 1;
const int BALANCE_DIR = 1;

// Bu cong suat khi chay tien
float MOTOR_A_GAIN_FORWARD = 0.9;
float MOTOR_B_GAIN_FORWARD = 1.0;

// Bu cong suat khi chay lui
float MOTOR_A_GAIN_BACKWARD = 0.9;
float MOTOR_B_GAIN_BACKWARD = 1.0;
// ==========================================
// 2. THONG SO MPU6050
// ==========================================

const float offsetX = 704.790;
const float offsetY = -233.920;
const float offsetZ = 6966.365;

const float scaleX = 1.007009;
const float scaleY = 0.998688;
const float scaleZ = 0.988825;

const float alpha = 0.99;

int16_t ax, ay, az;
int16_t gx, gy, gz;

float AX, AY, AZ;

float angle = 0;
float angleAcc = 0;
float angleOffset = 0;

float gyroOffset = 0;
float gyroRate = 0;

// ==========================================
// 3. THONG SO PID
// ==========================================

float Kp = 25.0;
float Ki = 0.0;
float Kd = 2.0;

float setpoint = 0.7;

float error = 0;
float integral = 0;
float output = 0;

const int MAX_PWM = 250;
const int MIN_PWM = 35;

const float FALL_ANGLE = 45.0;
const float START_ANGLE = 8.0;

const unsigned long LOOP_US = 5000;

unsigned long lastTime = 0;
unsigned long lastPrint = 0;

bool armed = false;
bool calibrated = false;
bool autoStart = true;

// ==========================================
// 4. DIEU KHIEN DONG CO
// ==========================================

void motor(int pwm, int in1, int in2, int speed) {

  speed = constrain(speed, -255, 255);

  if (speed == 0) {

    analogWrite(pwm, 0);

    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);

    return;
  }

  digitalWrite(in1, speed > 0);
  digitalWrite(in2, speed < 0);

  analogWrite(pwm, abs(speed));
}

void driveMotors(int speed) {

  speed = constrain(speed, -MAX_PWM, MAX_PWM);

  float gainA;
  float gainB;

  if (speed > 0) {

    // Chay tien
    gainA = MOTOR_A_GAIN_FORWARD;
    gainB = MOTOR_B_GAIN_FORWARD;

  } else {

    // Chay lui
    gainA = MOTOR_A_GAIN_BACKWARD;
    gainB = MOTOR_B_GAIN_BACKWARD;
  }

  int speedA = round(speed * gainA * MOTOR_A_DIR);
  int speedB = round(speed * gainB * MOTOR_B_DIR);

  speedA = constrain(speedA, -MAX_PWM, MAX_PWM);
  speedB = constrain(speedB, -MAX_PWM, MAX_PWM);

  motor(PWMA, AIN1, AIN2, speedA);
  motor(PWMB, BIN1, BIN2, speedB);
}

void stopMotors() {

  driveMotors(0);
}

void disarm() {

  armed = false;
  integral = 0;
  output = 0;

  stopMotors();

  digitalWrite(LED_PIN, LOW);
}

// ==========================================
// 5. GIAO TIEP MPU6050
// ==========================================

bool writeMPU(byte reg, byte value) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

int16_t readWord() {

  uint16_t h = Wire.read();
  uint16_t l = Wire.read();

  return (int16_t)((h << 8) | l);
}

bool readMPU() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(
      (uint8_t)MPU_ADDR,
      (uint8_t)14) != 14)
    return false;

  ax = readWord();
  ay = readWord();
  az = readWord();

  readWord();

  gx = readWord();
  gy = readWord();
  gz = readWord();

  AX = (ax - offsetX) * scaleX;
  AY = (ay - offsetY) * scaleY;
  AZ = (az - offsetZ) * scaleZ;

  return true;
}

float wrapAngle(float a) {

  while (a > 180) a -= 360;
  while (a < -180) a += 360;

  return a;
}

// ==========================================
// 6. HIEU CHUAN MPU6050
// ==========================================

void calibrate() {

  disarm();

  calibrated = false;

  Serial.println("KEEP ROBOT UPRIGHT");

  delay(2000);

  float sumX = 0;
  float sumZ = 0;
  float sumGyro = 0;

  const int samples = 500;

  for (int i = 0; i < samples; i++) {

    if (!readMPU()) {

      Serial.println("MPU ERROR");

      autoStart = false;

      return;
    }

    sumX += AX;
    sumZ += AZ;
    sumGyro += gy;

    delay(5);
  }

  angleOffset =
      atan2(-sumX, sumZ) * RAD_TO_DEG;

  gyroOffset = sumGyro / samples;

  angle = 0;
  angleAcc = 0;
  gyroRate = 0;

  integral = 0;
  output = 0;

  calibrated = true;

  Serial.println("CALIBRATION OK");

  lastTime = micros();
}

// ==========================================
// 7. COMPLEMENTARY FILTER
// ==========================================

bool updateAngle(float dt) {

  if (!readMPU())
    return false;

  angleAcc =
      atan2(-AX, AZ) * RAD_TO_DEG;

  angleAcc = wrapAngle(
      angleAcc - angleOffset
  );

  gyroRate = (gy - gyroOffset) / 131.0;

  float predicted = wrapAngle(
      angle + gyroRate * dt
  );

  angle = wrapAngle(
      predicted +
      (1.0 - alpha) *
      wrapAngle(angleAcc - predicted)
  );

  return true;
}

// ==========================================
// 8. TU DONG KICH HOAT
// ==========================================

void checkAutoStart() {

  if (armed || !autoStart || !calibrated)
    return;

  if (abs(angle - setpoint) < START_ANGLE &&
      abs(gyroRate) < 10.0) {

    armed = true;

    integral = 0;
    output = 0;

    digitalWrite(LED_PIN, HIGH);

    Serial.println("ROBOT STARTED");
  }
}

// ==========================================
// 9. PID CONTROLLER
// ==========================================

// ==========================================
// 9. ADAPTIVE PID + ANTI-FALL
// ==========================================

void updatePID(float dt) {

  error = angle - setpoint;

  float absError = abs(error);

  // Tinh muc do nguy hiem
  float danger = constrain(
    (absError - 3.0) / 7.0,
    0.0, 1.0
  );

  // Tu dong tang Kp toi da 60%
  float adaptiveKp = Kp * (1.0 + 0.2 * danger);

  // Tich phan
  integral += error * dt;

  integral = constrain(
    integral, -50.0, 50.0
  );

  // PID thich ung
  float P = adaptiveKp * error;
  float I = Ki * integral;
  float D = Kd * gyroRate;

  output = P + I + D;

  // Gioi han cong suat
  output = constrain(
    output, -MAX_PWM, MAX_PWM
  );

  int pwm = (int)output;

  // Bu vung chet dong co
  if (abs(pwm) > 10 &&
      abs(pwm) < MIN_PWM) {

    pwm = pwm > 0 ? MIN_PWM : -MIN_PWM;
  }

  driveMotors(pwm * BALANCE_DIR);
}
// ==========================================
// 10. LENH SERIAL
// ==========================================

void handleSerial() {

  if (!Serial.available())
    return;

  char c = Serial.read();

  if (c == 'x' || c == 'X') {

    autoStart = false;

    disarm();

    Serial.println("STOPPED");
  }

  else if (c == 's' || c == 'S') {

    autoStart = true;

    Serial.println("WAITING FOR UPRIGHT");
  }

  else if (c == 'c' || c == 'C') {

    autoStart = false;

    calibrate();

    Serial.println("SEND s TO START");

    lastTime = micros();
  }
}

// ==========================================
// 11. SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(LED_PIN, OUTPUT);

  stopMotors();

  digitalWrite(LED_PIN, LOW);

  Wire.begin();

  Wire.setClock(400000);

#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);
#endif

  bool ok = true;

  ok &= writeMPU(0x6B, 0x00);
  ok &= writeMPU(0x1C, 0x00);
  ok &= writeMPU(0x1B, 0x00);
  ok &= writeMPU(0x1A, 0x03);
  ok &= writeMPU(0x19, 0x04);

  if (!ok) {

    Serial.println("MPU INIT ERROR");

    autoStart = false;

    return;
  }

  delay(500);

  calibrate();

  lastTime = micros();
}

// ==========================================
// 12. LOOP
// ==========================================

void loop() {

  handleSerial();

  if (!calibrated) {

    stopMotors();

    return;
  }

  unsigned long now = micros();

  if (now - lastTime < LOOP_US)
    return;

  float dt =
      (now - lastTime) / 1000000.0;

  lastTime = now;

  // Bao ve loi thoi gian

  if (dt > 0.025) {

    disarm();

    autoStart = false;
    calibrated = false;

    Serial.println("TIMING ERROR");

    return;
  }

  // Doc MPU6050

  if (!updateAngle(dt)) {

    disarm();

    autoStart = false;
    calibrated = false;

    Serial.println("MPU READ ERROR");

    return;
  }

  // Tu dong khoi dong

  checkAutoStart();

  // Bao ve khi xe nga

  if (armed && abs(angle) > FALL_ANGLE) {

    disarm();

    autoStart = false;

    Serial.println("FALL DETECTED");
  }

  // Dieu khien PID lien tuc

  if (armed) {

    updatePID(dt);

  } else {

    stopMotors();
  }

  // Hien thi thong so

    // Hien thi thong so

  if (millis() - lastPrint >= 100) {

    lastPrint = millis();

    Serial.print("Angle:");
    Serial.print(angle, 2);

    Serial.print(" | Gyro:");
    Serial.print(gyroRate, 2);

    Serial.print(" | PWM:");
    Serial.print(output, 0);

    Serial.print(" | Error:");
    Serial.print(error, 2);

    Serial.print(" | Integral:");
    Serial.print(integral, 2);

    Serial.print(" | I:");
    Serial.print(Ki * integral, 2);

    Serial.print(" | ARMED:");
    Serial.println(armed);
  }
}