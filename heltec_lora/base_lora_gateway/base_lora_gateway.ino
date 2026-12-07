/*
 * Company Inspection Rover - Heltec ESP32 LoRa OLED (Laptop Base Gateway)
 * Plug into Windows Laptop USB port for live OLED telemetry & LoRa E-Stop.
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

// Must match rover_lora_node.ino (866.0 India IN865, 868.0 EU, or 915.0 US MHz):
// IMPORTANT: Always attach the LoRa antenna before powering/transmitting!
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
String usbBuffer = "";
unsigned long lastRxMs = 0;
unsigned long lastOledMs = 0;
unsigned long estopSentUntil = 0;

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
float lastSnr   = 0.0f;

void parseStat(const String &s) {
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
  char line1[32];
  if (!radioReady) {
    snprintf(line1, sizeof(line1), "BASE GW [NO RADIO]");
  } else if (lastRxMs == 0) {
    snprintf(line1, sizeof(line1), "BASE GW [WAIT RX]");
  } else {
    snprintf(line1, sizeof(line1), "BASE GW RSSI:%.0fdBm", lastRssi);
  }
  u8g2.drawStr(0, 11, line1);

  char line2[32];
  snprintf(line2, sizeof(line2), "LiD:%s US:%s", frontTxt.c_str(), ultraTxt.c_str());
  u8g2.drawStr(0, 27, line2);

  char line3[32];
  snprintf(line3, sizeof(line3), "Yaw:%s Ard:%s", yawTxt.c_str(), ardTxt == "1" ? "OK" : "NO");
  u8g2.drawStr(0, 43, line3);

  if (millis() < estopSentUntil) {
    u8g2.drawStr(0, 59, "SENT LoRa E-STOP!");
  } else if (safeTxt == "1") {
    u8g2.drawStr(0, 59, "ALERT: SAFETY STOP!");
  } else {
    char line4[32];
    unsigned long ageS = lastRxMs ? ((millis() - lastRxMs) / 1000UL) : 999UL;
    snprintf(line4, sizeof(line4), "WiFi:%s Age:%lus PRG=STP", wifiTxt.c_str(), ageS);
    u8g2.drawStr(0, 59, line4);
  }
  u8g2.sendBuffer();
}

void sendLoRaCommand(const String &cmd) {
  if (!radioReady) return;
  txBusy = true;
  for (int i = 0; i < 2; i++) {
    radio.transmit(cmd.c_str());
    delay(15);
  }
  txBusy = false;
  rxDone = false;
  radio.startReceive();
  if (cmd == "CMD,STOP") {
    estopSentUntil = millis() + 2000;
  }
}

void setup() {
  pinMode(BTN_PRG, INPUT_PULLUP);
  pinMode(VEXT_PIN, OUTPUT);
  digitalWrite(VEXT_PIN, LOW);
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
  Serial.println(radioReady ? "BASE_LORA_READY" : "BASE_LORA_ERR");
  drawOled();
}

void loop() {
  // 1. Hardware PRG button on Base Heltec -> instant LoRa Emergency Stop!
  if (digitalRead(BTN_PRG) == LOW) {
    sendLoRaCommand("CMD,STOP");
    Serial.println("EVENT,BTN_ESTOP");
    delay(250);
  }

  // 2. USB serial commands from laptop server.py (e.g. TX,CMD,STOP)
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      usbBuffer.trim();
      if (usbBuffer == "P") {
        Serial.println("BASE_LORA_OK");
      } else if (usbBuffer.startsWith("TX,")) {
        sendLoRaCommand(usbBuffer.substring(3));
      }
      usbBuffer = "";
    } else if (usbBuffer.length() < 96) {
      usbBuffer += ch;
    }
  }

  // 3. Receive LoRa telemetry packets from Rover Node (interrupt-driven)
  if (radioReady && rxDone) {
    rxDone = false;
    String rx = "";
    int st = radio.readData(rx);
    if (st == RADIOLIB_ERR_NONE && rx.length() > 0) {
      lastRssi = radio.getRSSI();
      lastSnr = radio.getSNR();
      lastRxMs = millis();
      rx.trim();
      if (rx.startsWith("STAT,")) {
        parseStat(rx);
      }
      Serial.print("LORA,");
      Serial.print(lastRssi, 1);
      Serial.print(",");
      Serial.print(lastSnr, 1);
      Serial.print(",");
      Serial.println(rx);
    }
    radio.startReceive();
  }

  if (millis() - lastOledMs >= 250) {
    lastOledMs = millis();
    drawOled();
  }
}
