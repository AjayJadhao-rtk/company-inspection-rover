/*
 * Company Inspection Rover - Heltec ESP32 LoRa OLED (Rover Node)
 * Mount on Rover & plug into Raspberry Pi 3B+ USB port.
 *
 * Libraries required in Arduino IDE (Library Manager):
 *   1. RadioLib (by Jan Gromes)
 *   2. U8g2 (by olikraus)
 *
 * BOARD SELECTION:
 *   Configured for Heltec WiFi LoRa 32 V1 (ESP32 + SX1276).
 *   Uncomment ONLY ONE board macro below matching your hardware:
 */
#define HELTEC_V1_SX1276
// #define HELTEC_V2_SX1278
// #define HELTEC_V3

// IMPORTANT: Always attach the LoRa antenna before powering/transmitting!
// SX1276 frequency: 866.0 (India IN865), 868.0 (EU), or 915.0 (US) MHz:
#define LORA_FREQ_MHZ 866.0

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RadioLib.h>
#include <U8g2lib.h>

#if defined(HELTEC_V3)
  #define VEXT_PIN    36
  #define OLED_SDA    17
  #define OLED_SCL    18
  #define OLED_RST    21
  #define LORA_SCK     9
  #define LORA_MISO   11
  #define LORA_MOSI   10
  #define LORA_NSS     8
  #define LORA_DIO1   14
  #define LORA_RST    12
  #define LORA_BUSY   13
  SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
#elif defined(HELTEC_V1_SX1276)
  #define VEXT_PIN    21
  #define OLED_SDA     4
  #define OLED_SCL    15
  #define OLED_RST    16
  #define LORA_SCK     5
  #define LORA_MISO   19
  #define LORA_MOSI   27
  #define LORA_NSS    18
  #define LORA_DIO0   26
  #define LORA_DIO1   33
  #define LORA_RST    14
  SX1276 radio = new Module(LORA_NSS, LORA_DIO0, LORA_RST, LORA_DIO1);
#else
  #define VEXT_PIN    21
  #define OLED_SDA     4
  #define OLED_SCL    15
  #define OLED_RST    16
  #define LORA_SCK     5
  #define LORA_MISO   19
  #define LORA_MOSI   27
  #define LORA_NSS    18
  #define LORA_DIO0   26
  #define LORA_RST    14
  SX1278 radio = new Module(LORA_NSS, LORA_DIO0, LORA_RST, RADIOLIB_NC);
#endif

U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, OLED_RST, OLED_SCL, OLED_SDA);

const int BTN_PRG = 0;

bool radioReady = false;
volatile bool rxDone = false;
volatile bool txBusy = false;
String piBuffer = "";
String lastStat = "STAT,-1.0,-1.0,NA,0,0,0";
unsigned long lastTxMs = 0;
unsigned long lastOledMs = 0;
unsigned long estopFlashUntil = 0;

#if defined(ESP8266) || defined(ESP32)
  ICACHE_RAM_ATTR
#endif
void onRadioIrq(void) {
  if (!txBusy) {
    rxDone = true;
  }
}

String frontTxt = "--";
String ultraTxt = "--";
String yawTxt   = "--";
String safeTxt  = "0";
String ardTxt   = "0";
String wifiTxt  = "0";
float lastRssi  = 0.0f;

void parseStat(const String &s) {
  // Format: STAT,front_m,ultra_cm,yaw_deg,safety_stop,ard_ok,wifi_clients
  String parts[7];
  int idx = 0;
  int start = 0;
  for (int i = 0; i <= (int)s.length() && idx < 7; i++) {
    if (i == (int)s.length() || s.charAt(i) == ',') {
      parts[idx++] = s.substring(start, i);
      start = i + 1;
    }
  }
  if (idx >= 7 && parts[0] == "STAT") {
    frontTxt = (parts[1].toFloat() > 0.0f) ? (parts[1] + "m") : "--";
    ultraTxt = (parts[2].toFloat() > 0.0f) ? (parts[2] + "cm") : "--";
    yawTxt   = (parts[3] != "NA") ? (parts[3] + "d") : "NA";
    safeTxt  = parts[4];
    ardTxt   = parts[5];
    wifiTxt  = parts[6];
  }
}

void drawOled() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 11, radioReady ? "ROVER NODE [LoRa OK]" : "ROVER NODE [NO RADIO]");

  char line2[32];
  snprintf(line2, sizeof(line2), "LiD:%s US:%s", frontTxt.c_str(), ultraTxt.c_str());
  u8g2.drawStr(0, 27, line2);

  char line3[32];
  snprintf(line3, sizeof(line3), "Yaw:%s Ard:%s", yawTxt.c_str(), ardTxt == "1" ? "OK" : "NO");
  u8g2.drawStr(0, 43, line3);

  if (millis() < estopFlashUntil) {
    u8g2.drawStr(0, 59, "!! LORA E-STOP TX/RX !!");
  } else if (safeTxt == "1") {
    u8g2.drawStr(0, 59, "STATE: SAFETY STOP!");
  } else {
    char line4[32];
    snprintf(line4, sizeof(line4), "WiFi:%s RSSI:%.0f", wifiTxt.c_str(), lastRssi);
    u8g2.drawStr(0, 59, line4);
  }
  u8g2.sendBuffer();
}

void setup() {
  pinMode(BTN_PRG, INPUT_PULLUP);
  pinMode(VEXT_PIN, OUTPUT);
  digitalWrite(VEXT_PIN, LOW);  // Enable OLED + LoRa Vext power on Heltec
  delay(50);

  Serial.begin(115200);
  Wire.begin(OLED_SDA, OLED_SCL);
  u8g2.begin();
  drawOled();

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
  ConfigLoRa_t config;
  config.frequency = RADIOLIB_UNIT_MEGA_FLT(LORA_FREQ_MHZ);
  config.bandwidth = RADIOLIB_UNIT_KILO(125);
  config.spreadingFactor = 9;
  config.codingRate = 7;
  config.syncWord = RADIOLIB_LORA_SYNC_WORD_PRIVATE;
  config.power = 17;
  config.preambleLength = 8;
  int state = radio.begin(config);
#else
  int state = radio.begin(LORA_FREQ_MHZ, 125.0, 9, 7);
  if (state == RADIOLIB_ERR_NONE) {
    radio.setOutputPower(17);
  }
#endif
  radioReady = (state == RADIOLIB_ERR_NONE);
  if (radioReady) {
#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
    radio.setIrqAction(onRadioIrq, true);
#else
    radio.setDio0Action(onRadioIrq, RISING);
#endif
    radio.startReceive();
  }
  Serial.println(radioReady ? "ROVER_LORA_READY" : "ROVER_LORA_ERR");
  drawOled();
}

void loop() {
  // 1. Physical PRG button emergency stop
  if (digitalRead(BTN_PRG) == LOW) {
    Serial.println("CMD,STOP");
    estopFlashUntil = millis() + 2000;
    delay(200);
  }

  // 2. Read status lines from Raspberry Pi
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      piBuffer.trim();
      if (piBuffer == "P") {
        Serial.println("ROVER_LORA_OK");
      } else if (piBuffer.startsWith("STAT,")) {
        lastStat = piBuffer;
        parseStat(lastStat);
      }
      piBuffer = "";
    } else if (piBuffer.length() < 96) {
      piBuffer += ch;
    }
  }

  // 3. Read incoming LoRa commands from Base Gateway (interrupt-driven)
  if (radioReady && rxDone) {
    rxDone = false;
    String rx = "";
    int st = radio.readData(rx);
    if (st == RADIOLIB_ERR_NONE && rx.length() > 0) {
      lastRssi = radio.getRSSI();
      rx.trim();
      if (rx.startsWith("CMD,")) {
        Serial.println(rx);  // Forward CMD,STOP etc. immediately to Pi
        if (rx == "CMD,STOP") {
          estopFlashUntil = millis() + 2500;
        }
      }
    }
    radio.startReceive();
  }

  // 4. Broadcast telemetry packet every 400 ms
  if (radioReady && millis() - lastTxMs >= 400) {
    lastTxMs = millis();
    txBusy = true;
    radio.transmit(lastStat);
    txBusy = false;
    rxDone = false;
    radio.startReceive();
  }

  if (millis() - lastOledMs >= 250) {
    lastOledMs = millis();
    drawOled();
  }
}
