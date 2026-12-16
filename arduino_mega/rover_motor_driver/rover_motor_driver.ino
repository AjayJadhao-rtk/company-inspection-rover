/*
 * Company Inspection Rover - Arduino Mega 2560 Motor, Ultrasonic & IMU Node
 *
 * L298N Motor Driver Wiring:
 *   ENA (Left PWM)  -> Pin 5
 *   IN1 (Left DirA) -> Pin 22
 *   IN2 (Left DirB) -> Pin 23
 *   ENB (Right PWM) -> Pin 6
 *   IN3 (Right DirA)-> Pin 24
 *   IN4 (Right DirB)-> Pin 25
 *   GND             -> Common GND with Battery, Pi 3, and Sensors
 *
 * HC-SR04 Front Ultrasonic Wiring (Detects glass, black obstacles, & low objects):
 *   VCC -> 5V
 *   GND -> GND
 *   TRIG-> Pin 8
 *   ECHO-> Pin 9  (recommended: 1k/2k voltage divider if long cable, or direct 5V on Mega)
 *
 * MPU-6050 6-Axis IMU Wiring (Heading / Yaw feedback for turning & SLAM):
 *   VCC -> 5V (GY-521 board has onboard 3.3V regulator)
 *   GND -> GND
 *   SDA -> Pin 20 (Mega Hardware I2C SDA)
 *   SCL -> Pin 21 (Mega Hardware I2C SCL)
 *   AD0 -> GND (I2C Address 0x68)
 *
 * Serial Protocol (115200 baud, newline terminated):
 *   RX:
 *     M,<left_pwm>,<right_pwm>   (-255..255)
 *     S                          Emergency stop
 *     P                          Ping -> replies PONG
 *     Z                          Zero IMU yaw heading -> replies OK,ZERO
 *   TX:
 *     SENS,<ultra_cm>,<yaw_deg>,<gas_raw>  (every 100 ms; -1.0 if ultrasonic N/A, NA if IMU N/A, 0..1023 MQ-2 ADC)
 *
 *   MQ-2 Gas Sensor Wiring (Arduino Mega):
 *     VCC -> 5V, GND -> GND, AO -> A0
 */

#include <Wire.h>

const int ENA = 5;
const int IN1 = 22;
const int IN2 = 23;

const int ENB = 6;
const int IN3 = 24;
const int IN4 = 25;

const int ULTRA_TRIG = 8;
const int ULTRA_ECHO = 9;
const int MQ2_PIN = A0;

const uint8_t MPU_ADDR = 0x68;
const unsigned long WATCHDOG_TIMEOUT_MS = 1000;
const unsigned long SENSOR_PUBLISH_MS = 100;

unsigned long lastCmdTime = 0;
unsigned long lastSensorPubMs = 0;
unsigned long lastImuSampleUs = 0;

bool imuReady = false;
float gyroZBias = 0.0f;
float yawDeg = 0.0f;
float ultraCm = -1.0f;
int gasRaw = 0;

String inputBuffer = "";

int clampPwm(int val) {
  if (val > 255) return 255;
  if (val < -255) return -255;
  return val;
}

float wrapDeg180(float deg) {
  while (deg >= 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

void setMotor(int pwmPin, int inA, int inB, int speed) {
  int pwm = clampPwm(speed);
  if (pwm > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
    analogWrite(pwmPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
    analogWrite(pwmPin, -pwm);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    analogWrite(pwmPin, 0);
  }
}

void stopMotors() {
  setMotor(ENA, IN1, IN2, 0);
  setMotor(ENB, IN3, IN4, 0);
}

bool readMpuGyroZRaw(int16_t &gzRaw) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);  // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  uint8_t n = Wire.requestFrom((int)MPU_ADDR, 2, (int)true);
  if (n != 2) {
    return false;
  }
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  gzRaw = (int16_t)((hi << 8) | lo);
  return true;
}

void initMPU6050() {
  Wire.begin();
  Wire.setClock(100000UL);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif

  // Probe PWR_MGMT_1 and wake MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) {
    imuReady = false;
    return;
  }

  // Configure gyro full-scale +/-250 deg/s (131 LSB/deg/s)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) {
    imuReady = false;
    return;
  }

  delay(40);
  long sum = 0;
  int valid = 0;
  for (int i = 0; i < 60; i++) {
    int16_t gz = 0;
    if (readMpuGyroZRaw(gz)) {
      sum += gz;
      valid++;
    }
    delay(4);
  }

  if (valid >= 20) {
    gyroZBias = (float)sum / (float)valid;
    imuReady = true;
    yawDeg = 0.0f;
    lastImuSampleUs = micros();
  } else {
    imuReady = false;
  }
}

void updateMPU6050() {
  if (!imuReady) {
    return;
  }
  unsigned long nowUs = micros();
  unsigned long dtUs = nowUs - lastImuSampleUs;
  if (dtUs < 10000UL) {
    return;  // ~100 Hz integration
  }
  lastImuSampleUs = nowUs;

  int16_t gzRaw = 0;
  if (!readMpuGyroZRaw(gzRaw)) {
    return;
  }

  float dt = (float)dtUs / 1000000.0f;
  if (dt > 0.25f) dt = 0.01f;

  // Sensitivity 131.0 LSB/(deg/s); CCW = positive Z yaw
  float gzDps = ((float)gzRaw - gyroZBias) / 131.0f;
  if (fabs(gzDps) < 0.75f) {
    gzDps = 0.0f;  // stationary zero-rate deadband prevents drift
  }
  yawDeg = wrapDeg180(yawDeg + gzDps * dt);
}

float readUltrasonicCm() {
  digitalWrite(ULTRA_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRA_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRA_TRIG, LOW);

  // 18 ms timeout (~3.1 m max) keeps loop responsive & safe for watchdog
  unsigned long duration = pulseIn(ULTRA_ECHO, HIGH, 18000UL);
  if (duration == 0) {
    return -1.0f;
  }
  float cm = ((float)duration * 0.0343f) * 0.5f;
  if (cm < 2.0f || cm > 320.0f) {
    return -1.0f;
  }
  return cm;
}

void publishSensors() {
  Serial.print("SENS,");
  if (ultraCm > 0.0f) {
    Serial.print(ultraCm, 1);
  } else {
    Serial.print("-1.0");
  }
  Serial.print(",");
  if (imuReady) {
    Serial.print(yawDeg, 1);
  } else {
    Serial.print("NA");
  }
  Serial.print(",");
  Serial.println(gasRaw);
}

int readMq2Raw() {
  long sum = 0;
  for (int i = 0; i < 4; i++) {
    sum += analogRead(MQ2_PIN);
  }
  return (int)(sum / 4);
}

void handleCommand(const String &rawCmd) {
  String cmd = rawCmd;
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "P") {
    Serial.println("PONG");
    return;
  }

  if (cmd == "Z") {
    yawDeg = 0.0f;
    Serial.println("OK,ZERO");
    return;
  }

  if (cmd == "S") {
    stopMotors();
    lastCmdTime = millis();
    Serial.println("OK,STOP");
    return;
  }

  if (cmd.startsWith("M,")) {
    int commaIdx = cmd.indexOf(',', 2);
    if (commaIdx > 2) {
      int left = cmd.substring(2, commaIdx).toInt();
      int right = cmd.substring(commaIdx + 1).toInt();
      setMotor(ENA, IN1, IN2, left);
      setMotor(ENB, IN3, IN4, right);
      lastCmdTime = millis();
      Serial.println("OK,M");
      return;
    }
  }

  Serial.println("ERR,CMD");
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(ULTRA_TRIG, OUTPUT);
  pinMode(ULTRA_ECHO, INPUT);
  digitalWrite(ULTRA_TRIG, LOW);

  stopMotors();
  Serial.begin(115200);
  Serial.setTimeout(50);

  initMPU6050();

  lastCmdTime = millis();
  lastSensorPubMs = millis();
  Serial.println("ROVER_MEGA_READY");
}

void loop() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (inputBuffer.length() > 0) {
        handleCommand(inputBuffer);
        inputBuffer = "";
      }
    } else if (inputBuffer.length() < 64) {
      inputBuffer += ch;
    }
  }

  updateMPU6050();

  unsigned long nowMs = millis();
  if (nowMs - lastSensorPubMs >= SENSOR_PUBLISH_MS) {
    lastSensorPubMs = nowMs;
    ultraCm = readUltrasonicCm();
    gasRaw = readMq2Raw();
    publishSensors();
  }

  if (nowMs - lastCmdTime > WATCHDOG_TIMEOUT_MS) {
    stopMotors();
  }
}
