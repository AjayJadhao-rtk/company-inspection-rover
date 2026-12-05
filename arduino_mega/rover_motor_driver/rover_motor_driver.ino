/*
 * Company Inspection Rover - Arduino Mega Motor Driver Firmware
 * Hardware: Arduino Mega 2560 + L298N Dual H-Bridge Motor Driver
 *
 * Pin Mapping (from user wiring):
 *   ENA -> Pin 5  (PWM)
 *   ENB -> Pin 6  (PWM)
 *   IN1 -> Pin 22 (If wired to 20/21 instead, change IN1/IN2 below)
 *   IN2 -> Pin 23
 *   IN3 -> Pin 24
 *   IN4 -> Pin 25
 *
 * Serial Protocol (115200 baud, newline-terminated):
 *   M,<left_pwm>,<right_pwm>\n   -> Drive motors, each in [-255, 255]
 *   S\n                          -> Immediate stop
 *   P\n                          -> Ping (replies "PONG\n")
 *
 * Safety Watchdog:
 *   Automatically stops both motors if no command is received within 1000 ms.
 */

const int ENA = 5;
const int IN1 = 22;
const int IN2 = 23;

const int ENB = 6;
const int IN3 = 24;
const int IN4 = 25;

const unsigned long WATCHDOG_TIMEOUT_MS = 1000;
unsigned long lastCmdTime = 0;

String inputBuffer = "";

void setMotor(int enPin, int inPin1, int inPin2, int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(inPin1, HIGH);
    digitalWrite(inPin2, LOW);
    analogWrite(enPin, speed);
  } else if (speed < 0) {
    digitalWrite(inPin1, LOW);
    digitalWrite(inPin2, HIGH);
    analogWrite(enPin, -speed);
  } else {
    digitalWrite(inPin1, LOW);
    digitalWrite(inPin2, LOW);
    analogWrite(enPin, 0);
  }
}

void stopMotors() {
  setMotor(ENA, IN1, IN2, 0);
  setMotor(ENB, IN3, IN4, 0);
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "P") {
    Serial.println("PONG");
    return;
  }

  if (cmd == "S") {
    stopMotors();
    lastCmdTime = millis();
    Serial.println("OK,STOP");
    return;
  }

  if (cmd.startsWith("M,")) {
    int firstComma = cmd.indexOf(',');
    int secondComma = cmd.indexOf(',', firstComma + 1);
    if (secondComma > firstComma) {
      int leftSpeed = cmd.substring(firstComma + 1, secondComma).toInt();
      int rightSpeed = cmd.substring(secondComma + 1).toInt();
      setMotor(ENA, IN1, IN2, leftSpeed);
      setMotor(ENB, IN3, IN4, rightSpeed);
      lastCmdTime = millis();
      Serial.print("OK,M,");
      Serial.print(leftSpeed);
      Serial.print(",");
      Serial.println(rightSpeed);
      return;
    }
  }

  Serial.print("ERR,UNKNOWN:");
  Serial.println(cmd);
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  Serial.begin(115200);
  while (!Serial) {
    ; // wait for serial port
  }
  lastCmdTime = millis();
  Serial.println("READY,ROVER_MEGA_L298N");
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuffer.length() > 0) {
        handleCommand(inputBuffer);
        inputBuffer = "";
      }
    } else {
      if (inputBuffer.length() < 64) {
        inputBuffer += c;
      }
    }
  }

  // Hardware safety timeout: stop if Pi disconnects or freezes
  if (millis() - lastCmdTime > WATCHDOG_TIMEOUT_MS) {
    stopMotors();
  }
}
