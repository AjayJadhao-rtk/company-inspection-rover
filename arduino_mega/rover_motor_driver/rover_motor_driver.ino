/*
 * Company Inspection Rover - Arduino Mega 2560 Motor, Encoder PID, Sensor, GPS & GSM Node
 *
 * L298N / BTS7960 Motor Driver Wiring:
 *   ENA (Left PWM)  -> Pin 5
 *   IN1 (Left DirA) -> Pin 22
 *   IN2 (Left DirB) -> Pin 23
 *   ENB (Right PWM) -> Pin 6
 *   IN3 (Right DirA)-> Pin 24
 *   IN4 (Right DirB)-> Pin 25
 *   GND             -> Common GND with Battery, Pi 5, and Sensors
 *
 * 12V Quadrature Encoder Wiring (Hardware External Interrupts):
 *   Left  Encoder A -> Pin 2  (INT4), B -> Pin 3  (INT5), VCC -> 5V, GND -> GND
 *   Right Encoder A -> Pin 18 (INT3), B -> Pin 19 (INT2), VCC -> 5V, GND -> GND
 *   (Note: Uses D18/D19 for encoders so GPS & GSM stay conflict-free on Serial2 & Serial3!)
 *
 * HC-SR04 Front Ultrasonic Wiring:
 *   VCC -> 5V, GND -> GND, TRIG -> Pin 8, ECHO -> Pin 9
 *
 * MPU-6050 6-Axis IMU Wiring:
 *   VCC -> 5V, GND -> GND, SDA -> Pin 20, SCL -> Pin 21, AD0 -> GND (0x68)
 *
 * MQ Gas Sensor Wiring (MQ-2 / MQ-135):
 *   VCC -> 5V, GND -> GND, AO -> Pin A0
 *
 * GPS Module (u-blox NEO-6M) Wiring on Serial2 (9600 baud):
 *   GPS TX -> Pin 17 (RX2), GPS RX -> Pin 16 (TX2), VCC -> 5V, GND -> GND
 *
 * GSM Module (SIM800L / A7670C / SIM900A) Wiring on Serial3 (9600 baud):
 *   GSM TX -> Pin 15 (RX3), GSM RX -> Pin 14 (TX3 via 1k/2k divider if 3.3V logic), GND -> GND
 *   Power SIM800L from dedicated 3.7V-4.2V 2A buck/LiPo (NOT Mega 5V pin!).
 *
 * Serial Protocol (115200 baud, newline terminated):
 *   RX:
 *     M,<left_pwm>,<right_pwm>     (-255..255)
 *     S                            Emergency stop
 *     P                            Ping -> replies PONG
 *     Z                            Zero IMU yaw & encoder totals -> replies OK,ZERO
 *     SMS,<phone>,<message>        Queue GSM alert SMS -> replies OK,SMS or ERR,SMS
 *   TX:
 *     SENS,<ultra_cm>,<yaw_deg>,<gas_raw>,<dL>,<dR>,<lat>,<lon>
 */

#include <Wire.h>

const int ENA = 5;
const int IN1 = 22;
const int IN2 = 23;

const int ENB = 6;
const int IN3 = 24;
const int IN4 = 25;

// Quadrature encoder pins (all 4 support attachInterrupt on Arduino Mega 2560)
const int ENC_L_A = 2;
const int ENC_L_B = 3;
const int ENC_R_A = 18;
const int ENC_R_B = 19;

const int ULTRA_TRIG = 8;
const int ULTRA_ECHO = 9;
const int MQ2_PIN = A0;

const uint8_t MPU_ADDR = 0x68;
const unsigned long WATCHDOG_TIMEOUT_MS = 1000;
const unsigned long PID_INTERVAL_MS = 50;
const unsigned long SENSOR_PUBLISH_MS = 100;
const float MAX_TICKS_PER_50MS = 42.0f;  // Calibrate to full-speed ticks/50ms for your 12V motor CPR

unsigned long lastCmdTime = 0;
unsigned long lastPidMs = 0;
unsigned long lastSensorPubMs = 0;
unsigned long lastImuSampleUs = 0;

// Sensor states
bool imuReady = false;
float gyroZBias = 0.0f;
float yawDeg = 0.0f;
float ultraCm = -1.0f;
int gasRaw = 0;

// Encoder states (volatile ISRs)
volatile long encTicksL = 0;
volatile long encTicksR = 0;
volatile bool encSeenL = false;
volatile bool encSeenR = false;
long lastPubEncL = 0;
long lastPubEncR = 0;
long lastPidEncL = 0;
long lastPidEncR = 0;

// Motor command + PI velocity trim
int cmdPwmL = 0;
int cmdPwmR = 0;
float pidIntegralL = 0.0f;
float pidIntegralR = 0.0f;

// GPS NMEA state (Serial2)
String gpsLine = "";
bool gpsValid = false;
double gpsLat = 0.0;
double gpsLon = 0.0;
unsigned long lastGpsFixMs = 0;

// Non-blocking GSM SMS state machine (Serial3)
enum GsmState { GSM_IDLE, GSM_WAIT_CMGF, GSM_WAIT_PROMPT, GSM_WAIT_DONE };
GsmState gsmState = GSM_IDLE;
unsigned long gsmStepMs = 0;
unsigned long lastSmsMs = 0;
String gsmPhone = "";
String gsmBody = "";

String inputBuffer = "";

// Fast quadrature decoding ISRs
void isrEncL() {
  bool a = digitalRead(ENC_L_A);
  bool b = digitalRead(ENC_L_B);
  encTicksL += (a == b) ? 1 : -1;
  encSeenL = true;
}

void isrEncLB() {
  bool a = digitalRead(ENC_L_A);
  bool b = digitalRead(ENC_L_B);
  encTicksL += (a != b) ? 1 : -1;
  encSeenL = true;
}

void isrEncR() {
  bool a = digitalRead(ENC_R_A);
  bool b = digitalRead(ENC_R_B);
  encTicksR += (a != b) ? 1 : -1;
  encSeenR = true;
}

void isrEncRB() {
  bool a = digitalRead(ENC_R_A);
  bool b = digitalRead(ENC_R_B);
  encTicksR += (a == b) ? 1 : -1;
  encSeenR = true;
}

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

void writeMotorHardware(int pwmPin, int inA, int inB, int speed) {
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
  cmdPwmL = 0;
  cmdPwmR = 0;
  pidIntegralL = 0.0f;
  pidIntegralR = 0.0f;
  writeMotorHardware(ENA, IN1, IN2, 0);
  writeMotorHardware(ENB, IN3, IN4, 0);
}

void updateMotorPid(unsigned long nowMs) {
  if (nowMs - lastPidMs < PID_INTERVAL_MS) return;
  lastPidMs = nowMs;

  long curL, curR;
  bool hasL, hasR;
  noInterrupts();
  curL = encTicksL;
  curR = encTicksR;
  hasL = encSeenL;
  hasR = encSeenR;
  interrupts();

  long dL = curL - lastPidEncL;
  long dR = curR - lastPidEncR;
  lastPidEncL = curL;
  lastPidEncR = curR;

  // Apply closed-loop PI trim ONLY once real encoder ticks are detected (failsafe if unplugged)
  int outL = cmdPwmL;
  if (abs(cmdPwmL) >= 20 && hasL) {
    float targetL = ((float)cmdPwmL / 255.0f) * MAX_TICKS_PER_50MS;
    float errL = targetL - (float)dL;
    pidIntegralL = constrain(pidIntegralL + errL * 0.45f, -45.0f, 45.0f);
    outL = clampPwm((int)((float)cmdPwmL + errL * 1.4f + pidIntegralL));
    if (cmdPwmL > 0 && outL < 0) outL = 0;
    if (cmdPwmL < 0 && outL > 0) outL = 0;
  } else {
    pidIntegralL = 0.0f;
  }

  int outR = cmdPwmR;
  if (abs(cmdPwmR) >= 20 && hasR) {
    float targetR = ((float)cmdPwmR / 255.0f) * MAX_TICKS_PER_50MS;
    float errR = targetR - (float)dR;
    pidIntegralR = constrain(pidIntegralR + errR * 0.45f, -45.0f, 45.0f);
    outR = clampPwm((int)((float)cmdPwmR + errR * 1.4f + pidIntegralR));
    if (cmdPwmR > 0 && outR < 0) outR = 0;
    if (cmdPwmR < 0 && outR > 0) outR = 0;
  } else {
    pidIntegralR = 0.0f;
  }

  writeMotorHardware(ENA, IN1, IN2, outL);
  writeMotorHardware(ENB, IN3, IN4, outR);
}

bool readMpuGyroZRaw(int16_t &gzRaw) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t n = Wire.requestFrom((int)MPU_ADDR, 2, (int)true);
  if (n != 2) return false;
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
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) {
    imuReady = false;
    return;
  }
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
  if (!imuReady) return;
  unsigned long nowUs = micros();
  unsigned long dtUs = nowUs - lastImuSampleUs;
  if (dtUs < 10000UL) return;
  lastImuSampleUs = nowUs;

  int16_t gzRaw = 0;
  if (!readMpuGyroZRaw(gzRaw)) return;

  float dt = (float)dtUs / 1000000.0f;
  if (dt > 0.25f) dt = 0.01f;
  float gzDps = ((float)gzRaw - gyroZBias) / 131.0f;
  if (fabs(gzDps) < 0.75f) gzDps = 0.0f;
  yawDeg = wrapDeg180(yawDeg + gzDps * dt);
}

float readUltrasonicCm() {
  digitalWrite(ULTRA_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRA_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRA_TRIG, LOW);

  unsigned long duration = pulseIn(ULTRA_ECHO, HIGH, 18000UL);
  if (duration == 0) return -1.0f;
  float cm = ((float)duration * 0.0343f) * 0.5f;
  if (cm < 2.0f || cm > 320.0f) return -1.0f;
  return cm;
}

int readMq2Raw() {
  long sum = 0;
  for (int i = 0; i < 4; i++) {
    sum += analogRead(MQ2_PIN);
  }
  return (int)(sum / 4);
}

double nmeaToDeg(const String &val, const String &hemi) {
  if (val.length() < 4) return 0.0;
  int dotIdx = val.indexOf('.');
  int degDigits = (dotIdx > 4) ? (dotIdx - 2) : 2;
  double d = val.substring(0, degDigits).toFloat();
  double m = val.substring(degDigits).toFloat();
  double res = d + (m / 60.0);
  if (hemi == "S" || hemi == "W") res = -res;
  return res;
}

void parseNmeaLine(const String &line) {
  // Parse $GPRMC or $GNRMC: fields 2=status(A), 3=lat, 4=N/S, 5=lon, 6=E/W
  if (!line.startsWith("$GPRMC,") && !line.startsWith("$GNRMC,")) return;
  String fields[8];
  int idx = 0, start = 0;
  for (int i = 0; i <= (int)line.length() && idx < 8; i++) {
    if (i == (int)line.length() || line.charAt(i) == ',') {
      fields[idx++] = line.substring(start, i);
      start = i + 1;
    }
  }
  if (idx >= 7 && fields[2] == "A" && fields[3].length() > 3 && fields[5].length() > 4) {
    gpsLat = nmeaToDeg(fields[3], fields[4]);
    gpsLon = nmeaToDeg(fields[5], fields[6]);
    gpsValid = true;
    lastGpsFixMs = millis();
  }
}

void pollGpsSerial() {
  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();
    if (c == '\n' || c == '\r') {
      if (gpsLine.length() > 10) {
        parseNmeaLine(gpsLine);
      }
      gpsLine = "";
    } else if (gpsLine.length() < 96) {
      gpsLine += c;
    }
  }
  if (gpsValid && (millis() - lastGpsFixMs > 10000UL)) {
    gpsValid = false;
  }
}

void pollGsmStateMachine() {
  while (Serial3.available() > 0) {
    Serial3.read();  // drain module echo/responses cleanly
  }
  if (gsmState == GSM_IDLE) return;
  unsigned long elapsed = millis() - gsmStepMs;
  if (gsmState == GSM_WAIT_CMGF && elapsed >= 250UL) {
    Serial3.print("AT+CMGS=\"");
    Serial3.print(gsmPhone);
    Serial3.print("\"\r\n");
    gsmState = GSM_WAIT_PROMPT;
    gsmStepMs = millis();
  } else if (gsmState == GSM_WAIT_PROMPT && elapsed >= 400UL) {
    Serial3.print(gsmBody);
    Serial3.write(26);  // Ctrl+Z send SMS
    gsmState = GSM_WAIT_DONE;
    gsmStepMs = millis();
  } else if (gsmState == GSM_WAIT_DONE && elapsed >= 1200UL) {
    gsmState = GSM_IDLE;
  }
}

void publishSensors() {
  long curL, curR;
  noInterrupts();
  curL = encTicksL;
  curR = encTicksR;
  interrupts();
  long dL = curL - lastPubEncL;
  long dR = curR - lastPubEncR;
  lastPubEncL = curL;
  lastPubEncR = curR;

  Serial.print("SENS,");
  if (ultraCm > 0.0f) Serial.print(ultraCm, 1);
  else Serial.print("-1.0");

  Serial.print(",");
  if (imuReady) Serial.print(yawDeg, 1);
  else Serial.print("NA");

  Serial.print(",");
  Serial.print(gasRaw);

  Serial.print(",");
  Serial.print(dL);
  Serial.print(",");
  Serial.print(dR);

  Serial.print(",");
  if (gpsValid) {
    Serial.print(gpsLat, 6);
    Serial.print(",");
    Serial.println(gpsLon, 6);
  } else {
    Serial.println("NA,NA");
  }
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
    noInterrupts();
    encTicksL = 0;
    encTicksR = 0;
    interrupts();
    lastPubEncL = 0;
    lastPubEncR = 0;
    lastPidEncL = 0;
    lastPidEncR = 0;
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
      cmdPwmL = clampPwm(cmd.substring(2, commaIdx).toInt());
      cmdPwmR = clampPwm(cmd.substring(commaIdx + 1).toInt());
      if (cmdPwmL == 0 && cmdPwmR == 0) {
        stopMotors();
      } else {
        writeMotorHardware(ENA, IN1, IN2, cmdPwmL);
        writeMotorHardware(ENB, IN3, IN4, cmdPwmR);
      }
      lastCmdTime = millis();
      Serial.println("OK,M");
      return;
    }
  }

  if (cmd.startsWith("SMS,")) {
    int commaIdx = cmd.indexOf(',', 4);
    unsigned long now = millis();
    if (commaIdx > 4 && gsmState == GSM_IDLE && (now - lastSmsMs > 15000UL || lastSmsMs == 0)) {
      gsmPhone = cmd.substring(4, commaIdx);
      gsmPhone.trim();
      gsmBody = cmd.substring(commaIdx + 1);
      gsmBody.trim();
      if (gsmPhone.length() >= 7 && gsmBody.length() > 0) {
        lastSmsMs = now;
        Serial3.print("AT+CMGF=1\r\n");
        gsmState = GSM_WAIT_CMGF;
        gsmStepMs = now;
        Serial.println("OK,SMS");
        return;
      }
    }
    Serial.println("ERR,SMS");
    return;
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

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrEncLB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrEncR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrEncRB, CHANGE);

  pinMode(ULTRA_TRIG, OUTPUT);
  pinMode(ULTRA_ECHO, INPUT);
  digitalWrite(ULTRA_TRIG, LOW);

  stopMotors();
  Serial.begin(115200);
  Serial.setTimeout(50);
  Serial2.begin(9600);  // GPS NEO-6M
  Serial3.begin(9600);  // GSM SIM800L / A7670C

  initMPU6050();

  lastCmdTime = millis();
  lastPidMs = millis();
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
    } else if (inputBuffer.length() < 96) {
      inputBuffer += ch;
    }
  }

  pollGpsSerial();
  pollGsmStateMachine();
  updateMPU6050();

  unsigned long nowMs = millis();
  if (nowMs - lastCmdTime > WATCHDOG_TIMEOUT_MS) {
    stopMotors();
  } else {
    updateMotorPid(nowMs);
  }

  if (nowMs - lastSensorPubMs >= SENSOR_PUBLISH_MS) {
    lastSensorPubMs = nowMs;
    ultraCm = readUltrasonicCm();
    gasRaw = readMq2Raw();
    publishSensors();
  }
}
