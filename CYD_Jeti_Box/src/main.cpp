#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include <soc/uart_reg.h>
#include <array>
#include <cstring>

// --- PIN-DEFINITIONEN CYD DUAL-USB ---
#define JETI_PIN 22          // Vorderkante Links: Daten-Bus (Jeti, Monitor, SBUS, S.Port RX)
#define JETI_BAUD 9750       // Jeti Duplex Baudrate (~102.5 us pro Bit)
#define SERVO_PIN 27         // Vorderkante Mitte: PWM-Ausgang Servotester
#define SPORT_TX_PIN 17      // ESP32 Pin 11 (IO17): über 1 kOhm Widerstand an Pin 22

// Touch Pins (separater SPI Bus beim Dual-USB CYD)
#define XPT2046_IRQ 36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK 25
#define XPT2046_CS 33

SPIClass touchSPI = SPIClass(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);
TFT_eSPI tft = TFT_eSPI();

// --- JETI TASTENCODES ---
#define JETI_KEY_NONE  0xF0
#define JETI_KEY_UP    0xD0
#define JETI_KEY_DOWN  0xB0
#define JETI_KEY_LEFT  0x70
#define JETI_KEY_RIGHT 0xE0

volatile uint8_t pendingKey = JETI_KEY_NONE;
volatile uint32_t keyHoldUntil = 0;

// --- MULTITOOL MODI (6 ARBEITSMODI + HAUPTMENÜ) ---
enum ToolMode {
  MODE_JETIBOX = 0,
  MODE_TELEMETRY = 1,
  MODE_MINMAX = 2,
  MODE_MONITOR = 3,
  MODE_SERVO = 4,
  MODE_SPORT = 5,
  MODE_MENU = 6
};
ToolMode currentMode = MODE_MENU;

// --- VARIABLEN SERVOTESTER ---
int servoPulseUs = 1500;
bool servoSweep = false;
int servoSweepDir = 15;
uint32_t lastSweepTick = 0;

// --- VARIABLEN SBUS DECODER ---
uint16_t sbusChannels[16] = {0};
bool sbusFailsafe = false;
bool sbusFrameLost = false;
uint32_t sbusFrameCount = 0;

// --- VARIABLEN SERIAL MONITOR ---
const uint32_t monBauds[4] = {9600, 57600, 115200, 100000};
const char* monLabels[4]   = {"9600 8N1", "57600 8N1", "115200 8N1", "100k 8E2 (SBUS)"};
uint8_t monBaudIdx = 2;
bool monHexView = true;
uint32_t monByteCount = 0;
char monPreview[180] = {0};
uint8_t monPreviewLen = 0;
bool monPaused = false;

// --- VARIABLEN FRSKY S.PORT ---
struct SPortSensorItem {
  bool active = false;
  uint16_t dataId = 0;
  char name[14];
  char unit[6];
  float value = 0.0f;
  uint8_t decimals = 1;
};

#define MAX_SPORT_ITEMS 24
std::array<SPortSensorItem, MAX_SPORT_ITEMS> sportItems{};
uint32_t sportFrameCount = 0;
uint8_t sportPage = 0;
bool sportActivePoll = true;
bool sportAltZeroSet = false;
float sportAltZeroVal = 0.0f;

// --- DATENSTRUKTUREN FÜR JETI DASHBOARD ---
struct ExSensorItem {
  bool active = false;
  bool isTextValue = false;
  std::array<char, 16> label{};
  std::array<char, 8> unit{};
  std::array<char, 20> textVal{};
  float value = 0.0f;
  float minVal = 999999.0f;
  float maxVal = -999999.0f;
  uint8_t decimals = 0;
  uint32_t lastUpdate = 0;
};

#define MAX_EX_ITEMS 16
std::array<ExSensorItem, MAX_EX_ITEMS> exItems{};
std::array<char, 17> sensorName = {"JETI EX"};

std::array<char, 17> jbLine1 = {"Warte auf Jeti.."};
std::array<char, 17> jbLine2 = {"                "};
bool jbUpdated = true;
bool exUpdated = false;
bool fullRedraw = true;

portMUX_TYPE jetiMux = portMUX_INITIALIZER_UNLOCKED;

// =========================================================================
// JETIBOX TASTEN-QUITTUNG SENDEN
// =========================================================================
void replyJetiKey(uint8_t keyByte) {
  pinMatrixInDetach(U2RXD_IN_IDX, false, false);

  gpio_set_direction((gpio_num_t)JETI_PIN, GPIO_MODE_INPUT);
  gpio_set_pull_mode((gpio_num_t)JETI_PIN, GPIO_PULLUP_ONLY);
  GPIO.out_w1tc = (1 << JETI_PIN);

  delayMicroseconds(2000);

  uint8_t ones = __builtin_popcount(keyByte);
  bool oddParityBit = (ones % 2 == 0);

  portENTER_CRITICAL(&jetiMux);
  int64_t t = esp_timer_get_time();

  GPIO.enable_w1ts = (1 << JETI_PIN);
  while (esp_timer_get_time() - t < 104);

  for (int i = 0; i < 8; i++) {
    t += 104;
    if ((keyByte >> i) & 1) GPIO.enable_w1tc = (1 << JETI_PIN);
    else                    GPIO.enable_w1ts = (1 << JETI_PIN);
    while (esp_timer_get_time() - t < 104);
  }

  t += 104;
  GPIO.enable_w1ts = (1 << JETI_PIN);
  while (esp_timer_get_time() - t < 104);

  t += 104;
  if (oddParityBit) GPIO.enable_w1tc = (1 << JETI_PIN);
  else              GPIO.enable_w1ts = (1 << JETI_PIN);
  while (esp_timer_get_time() - t < 104);

  t += 104;
  GPIO.enable_w1tc = (1 << JETI_PIN);
  while (esp_timer_get_time() - t < 208);

  portEXIT_CRITICAL(&jetiMux);

  pinMatrixInAttach(JETI_PIN, U2RXD_IN_IDX, false);
  while (Serial2.available()) Serial2.read();
}

// =========================================================================
// JETI EX PROTOKOLL PARSER
// =========================================================================
void parseExPacket(const uint8_t *rawBuf, uint8_t totalLen) {
  if (totalLen < 10) return;

  uint8_t exbuf[64];
  if (totalLen > sizeof(exbuf)) return;
  memcpy(exbuf, rawBuf, totalLen);

  uint8_t n = totalLen - 1;

  if (exbuf[1] == 0x2F) {
    uint8_t cryptcode[4] = { 0x52, 0x1C, 0x6C, 0x23 };
    uint8_t key = exbuf[7];

    for (uint8_t i = 9; i < n; i++) {
      if (key & 0x02)
        exbuf[i] ^= 0x3F;
      exbuf[i] = exbuf[i] ^ key ^ (cryptcode[i % 4] + ((i % 2) ? ((i - 8) & 0xFC) : 0));
    }

    exbuf[9] ^= 32;
    if (!(exbuf[2] & 0x02))
      exbuf[8] ^= 0x3F;
    exbuf[8] = exbuf[8] ^ key ^ 0x6D;
  }

  uint8_t typeByte = (exbuf[1] == 0x2F) ? exbuf[2] : exbuf[1];
  uint8_t packetType = (typeByte >> 6) & 0x03;
  uint8_t startOffset = (exbuf[1] == 0x2F) ? 8 : 6;

  if (packetType == 0) {
    uint8_t id = exbuf[startOffset];
    uint8_t lenName = (exbuf[startOffset + 1] >> 3) & 0x1F;
    uint8_t lenUnit = exbuf[startOffset + 1] & 0x07;

    if (startOffset + 2 + lenName + lenUnit <= n) {
      if (id == 0) {
        uint8_t copyLen = min((int)lenName, 15);
        memcpy(sensorName.data(), exbuf + startOffset + 2, copyLen);
        sensorName.at(copyLen) = '\0';
      } else if (id < MAX_EX_ITEMS) {
        exItems.at(id).active = true;
        uint8_t lLen = min((int)lenName, 11);
        memcpy(exItems.at(id).label.data(), exbuf + startOffset + 2, lLen);
        exItems.at(id).label.at(lLen) = '\0';

        uint8_t uPos = 0;
        for (uint8_t k = 0; k < lenUnit && uPos < 5; k++) {
          uint8_t ch = exbuf[startOffset + 2 + lenName + k];
          if (ch >= 32 && ch <= 126) {
            exItems.at(id).unit.at(uPos++) = (char)ch;
          }
        }
        exItems.at(id).unit.at(uPos) = '\0';
      }
      exUpdated = true;
    }
  } else if (packetType == 1) {
    uint8_t pos = startOffset;
    while (pos < n) {
      uint8_t id = (exbuf[pos] >> 4) & 0x0F;
      uint8_t dataType = exbuf[pos] & 0x0F;
      pos++;

      if (id == 0 && pos < n) {
        id = exbuf[pos++];
      }

      int32_t rawVal = 0;
      uint8_t decPlaces = 0;
      bool valid = false;
      bool isSpecialText = false;
      char specialBuf[20] = {0};

      if (dataType == 0 && pos < n) {
        uint8_t b0 = exbuf[pos++];
        decPlaces = (b0 >> 5) & 0x03;
        rawVal = b0 & 0x1F;
        if (b0 & 0x80) rawVal = -rawVal;
        valid = true;
      } else if (dataType == 1 && pos + 1 < n) {
        uint8_t b0 = exbuf[pos++];
        uint8_t b1 = exbuf[pos++];
        decPlaces = (b1 >> 5) & 0x03;
        rawVal = ((b1 & 0x1F) << 8) | b0;
        if (b1 & 0x80) rawVal = -rawVal;
        valid = true;
      } else if (dataType == 4 && pos + 2 < n) {
        uint8_t b0 = exbuf[pos++];
        uint8_t b1 = exbuf[pos++];
        uint8_t b2 = exbuf[pos++];
        decPlaces = (b2 >> 5) & 0x03;
        rawVal = ((int32_t)(b2 & 0x1F) << 16) | ((int32_t)b1 << 8) | b0;
        if (b2 & 0x80) rawVal = -rawVal;
        valid = true;
      } else if (dataType == 5 && pos + 2 < n) {
        uint8_t b0 = exbuf[pos++];
        uint8_t b1 = exbuf[pos++];
        uint8_t b2 = exbuf[pos++];
        if (b2 & 0x20) snprintf(specialBuf, sizeof(specialBuf), "%02d.%02d.%02d", b2 & 0x1F, b1, b0);
        else           snprintf(specialBuf, sizeof(specialBuf), "%02d:%02d:%02d", b2 & 0x1F, b1, b0);
        isSpecialText = true;
        valid = true;
      } else if (dataType == 8 && pos + 3 < n) {
        uint8_t b0 = exbuf[pos++];
        uint8_t b1 = exbuf[pos++];
        uint8_t b2 = exbuf[pos++];
        uint8_t b3 = exbuf[pos++];
        decPlaces = (b3 >> 5) & 0x03;
        rawVal = ((int32_t)(b3 & 0x1F) << 24) | ((int32_t)b2 << 16) | ((int32_t)b1 << 8) | b0;
        if (b3 & 0x80) rawVal = -rawVal;
        valid = true;
      } else if (dataType == 9 && pos + 3 < n) {
        uint8_t b0 = exbuf[pos++];
        uint8_t b1 = exbuf[pos++];
        uint8_t b2 = exbuf[pos++];
        uint8_t b3 = exbuf[pos++];
        uint16_t deg = ((uint16_t)(b3 & 0x01) << 8) | b2;
        uint16_t min16 = ((uint16_t)b1 << 8) | b0;
        float minDec = min16 / 1000.0f;
        bool isLon = (b3 & 0x20);
        bool isNeg = (b3 & 0x40);
        char dir = isLon ? (isNeg ? 'W' : 'E') : (isNeg ? 'S' : 'N');
        snprintf(specialBuf, sizeof(specialBuf), "%c%d %.2f'", dir, deg, minDec);
        isSpecialText = true;
        valid = true;
      } else {
        break;
      }

      if (valid && id < MAX_EX_ITEMS) {
        exItems.at(id).active = true;
        exItems.at(id).lastUpdate = millis();

        if (isSpecialText) {
          exItems.at(id).isTextValue = true;
          strncpy(exItems.at(id).textVal.data(), specialBuf, 19);
          exItems.at(id).textVal.at(19) = '\0';
        } else {
          exItems.at(id).isTextValue = false;
          float divider = 1.0f;
          for (uint8_t d = 0; d < decPlaces; d++) divider *= 10.0f;

          float val = (float)rawVal / divider;
          exItems.at(id).decimals = decPlaces;
          exItems.at(id).value = val;
          if (val < exItems.at(id).minVal) exItems.at(id).minVal = val;
          if (val > exItems.at(id).maxVal) exItems.at(id).maxVal = val;
        }

        if (exItems.at(id).label.at(0) == '\0') {
snprintf(exItems.at(id).label.data(), exItems.at(id).label.size(), "Wert %d", id);
}
exUpdated = true;
}
}
}
}
// =========================================================================
// JETI STREAM AUS HARDWARE-UART LESEN
// =========================================================================
void processJetiSerial() {
static std::array<char, 34> textBuf{};
static uint8_t textPos = 0;
static bool readingText = false;
static std::array<uint8_t, 64> exBuf{};
static uint8_t exIdx = 0;
static uint8_t expectedExLen = 0;
static bool readingEx = false;
while (Serial2.available()) {
uint8_t b = Serial2.read();
if (b == 0xFE) {
readingText = true;
readingEx = false;
textPos = 0;
continue;
}
if (b == 0xFF && readingText) {
readingText = false;
uint8_t keyToSend = (millis() < keyHoldUntil) ? pendingKey : JETI_KEY_NONE;
replyJetiKey(keyToSend);
if (textPos >= 32) {
memcpy(jbLine1.data(), textBuf.data(), 16);
jbLine1.back() = '\0';
memcpy(jbLine2.data(), textBuf.data() + 16, 16);
jbLine2.back() = '\0';
jbUpdated = true;
}
continue;
}
if (readingText) {
if (textPos < 32) {
if (b == 0x7E) textBuf.at(textPos++) = '>';
else if (b == 0x7F) textBuf.at(textPos++) = '<';
else textBuf.at(textPos++) = (b >= 32 && b <= 126) ? (char)b : ' ';
}
continue;
}
if (b == 0x7E && !readingEx) {
readingEx = true;
exIdx = 0;
expectedExLen = 0;
exBuf.at(exIdx++) = b;
continue;
}
if (readingEx) {
if (exIdx == 1 && b == 0x7E) continue;
if (exIdx < exBuf.size()) {
exBuf.at(exIdx++) = b;
if (exIdx == 2 && b != 0x2F) {
expectedExLen = (b & 0x3F) + 2;
} else if (exIdx == 3 && exBuf[1] == 0x2F) {
expectedExLen = (b & 0x3F) + 3;
}
if (expectedExLen > 0 && exIdx >= expectedExLen) {
parseExPacket(exBuf.data(), exIdx);
readingEx = false;
exIdx = 0;
}
} else {
readingEx = false;
exIdx = 0;
}
}
}
}
// =========================================================================
// SERIAL MONITOR & SBUS DECODER
// =========================================================================
void processMonitorSerial() {
static uint8_t sbusBuf[25];
static uint8_t sbusIdx = 0;
static uint32_t lastSbusByteMs = 0;
static uint32_t lastMonPollMs = 0;

//  if (monBaudIdx == 1 && !monPaused && (millis() - lastMonPollMs >= 30)) {
//   lastMonPollMs = millis();
//   Serial2.write(0x7E);
//   Serial2.write(0x22);
//   Serial2.flush();
// }

while (Serial2.available()) {
uint8_t b = Serial2.read();
if (monPaused) continue;
Serial.write(b);
monByteCount++;
if (monBaudIdx == 3) {
if (millis() - lastSbusByteMs > 4) sbusIdx = 0;
lastSbusByteMs = millis();
if (sbusIdx == 0 && b != 0x0F) {
} else if (sbusIdx < 25) {
sbusBuf[sbusIdx++] = b;
if (sbusIdx == 25) {
sbusIdx = 0;
if (sbusBuf[0] == 0x0F && (sbusBuf[24] == 0x00 || (sbusBuf[24] & 0x0F) == 0x04)) {
sbusChannels[0]  = ((sbusBuf[1]       | sbusBuf[2]  << 8) & 0x07FF);
sbusChannels[1]  = ((sbusBuf[2]  >> 3 | sbusBuf[3]  << 5) & 0x07FF);
sbusChannels[2]  = ((sbusBuf[3]  >> 6 | sbusBuf[4]  << 2 | sbusBuf[5] << 10) & 0x07FF);
sbusChannels[3]  = ((sbusBuf[5]  >> 1 | sbusBuf[6]  << 7) & 0x07FF);
sbusChannels[4]  = ((sbusBuf[6]  >> 4 | sbusBuf[7]  << 4) & 0x07FF);
sbusChannels[5]  = ((sbusBuf[7]  >> 7 | sbusBuf[8]  << 1 | sbusBuf[9] << 9) & 0x07FF);
sbusChannels[6]  = ((sbusBuf[9]  >> 2 | sbusBuf[10] << 6) & 0x07FF);
sbusChannels[7]  = ((sbusBuf[10] >> 5 | sbusBuf[11] << 3) & 0x07FF);
sbusChannels[8]  = ((sbusBuf[12]      | sbusBuf[13] << 8) & 0x07FF);
sbusChannels[9]  = ((sbusBuf[13] >> 3 | sbusBuf[14] << 5) & 0x07FF);
sbusChannels[10] = ((sbusBuf[14] >> 6 | sbusBuf[15] << 2 | sbusBuf[16] << 10) & 0x07FF);
sbusChannels[11] = ((sbusBuf[16] >> 1 | sbusBuf[17] << 7) & 0x07FF);
sbusChannels[12] = ((sbusBuf[17] >> 4 | sbusBuf[18] << 4) & 0x07FF);
sbusChannels[13] = ((sbusBuf[18] >> 7 | sbusBuf[19] << 1 | sbusBuf[20] << 9) & 0x07FF);
sbusChannels[14] = ((sbusBuf[20] >> 2 | sbusBuf[21] << 6) & 0x07FF);
sbusChannels[15] = ((sbusBuf[21] >> 5 | sbusBuf[22] << 3) & 0x07FF);
sbusFrameLost = (sbusBuf[23] & 0x04) != 0;
sbusFailsafe  = (sbusBuf[23] & 0x08) != 0;
sbusFrameCount++;
}
}
}
}
if (monPreviewLen > 120) {
memmove(monPreview, monPreview + 24, monPreviewLen - 24);
monPreviewLen -= 24;
monPreview[monPreviewLen] = '\0';
}
if (monHexView) {
char hexStr[5];
snprintf(hexStr, sizeof(hexStr), "%02X ", b);
if (monPreviewLen + 3 < sizeof(monPreview)) {
strcat(monPreview, hexStr);
monPreviewLen += 3;
}
} else {
char c = (b >= 32 && b <= 126) ? (char)b : '.';
if (monPreviewLen + 1 < sizeof(monPreview)) {
monPreview[monPreviewLen++] = c;
monPreview[monPreviewLen] = '\0';
}
}
}
}
// =========================================================================
// SERVOTESTER PWM
// =========================================================================
void setupServoPwm() {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
ledcAttach(SERVO_PIN, 50, 16);
#else
ledcSetup(0, 50, 16);
ledcAttachPin(SERVO_PIN, 0);
#endif
}
void setServoMicroseconds(int us) {
servoPulseUs = constrain(us, 800, 2200);
uint32_t duty = (uint32_t)((servoPulseUs / 20000.0f) * 65535.0f);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
ledcWrite(SERVO_PIN, duty);
#else
ledcWrite(0, duty);
#endif
}
// =========================================================================
// FRSKY S.PORT POLLING & DECODER (RX=22, TX=17 VIA 1K OHM, INVERTIERT)
// =========================================================================
void updateSPortValue(uint16_t dataId, const char* name, const char* unit, float val, uint8_t dec) {
int freeSlot = -1;
for (int i = 0; i < MAX_SPORT_ITEMS; i++) {
if (sportItems[i].active && sportItems[i].dataId == dataId) {
sportItems[i].value = val;
return;
}
if (!sportItems[i].active && freeSlot == -1) freeSlot = i;
}
if (freeSlot != -1) {
sportItems[freeSlot].active = true;
sportItems[freeSlot].dataId = dataId;
strncpy(sportItems[freeSlot].name, name, 13);
sportItems[freeSlot].name[13] = '\0';
strncpy(sportItems[freeSlot].unit, unit, 5);
sportItems[freeSlot].unit[5] = '\0';
sportItems[freeSlot].value = val;
sportItems[freeSlot].decimals = dec;
}
}
void decodeRealSPortFrame(uint16_t appId, int32_t raw) {
sportFrameCount++;
if (appId >= 0x0100 && appId <= 0x010F) {
float rawMeters = raw / 100.0f;
if (!sportAltZeroSet) {
sportAltZeroVal = rawMeters;
sportAltZeroSet = true;
}
updateSPortValue(appId, "Hoehe", "m", rawMeters - sportAltZeroVal, 1);
} else if (appId >= 0x0110 && appId <= 0x011F) {
updateSPortValue(appId, "Vario", "m/s", raw / 100.0f, 2);
} else if (appId >= 0x0200 && appId <= 0x020F) {
updateSPortValue(appId, "Strom V2", "A", raw / 10.0f, 2);
} else if (appId >= 0x0210 && appId <= 0x021F) {
updateSPortValue(appId, "Volt 1", "V", raw / 100.0f, 2);
} else if (appId >= 0x0400 && appId <= 0x040F) {
updateSPortValue(appId, "Temp 1", "C", (float)raw, 1);
} else if (appId >= 0x0500 && appId <= 0x050F) {
updateSPortValue(appId, "RPM", "rpm", (float)raw, 0);
} else if (appId >= 0x0800 && appId <= 0x080F) {
bool isLon = (raw & 0x80000000) != 0;
bool isNeg = (raw & 0x40000000) != 0;
uint32_t val = raw & 0x3FFFFFFF;
float deg = val / 600000.0f;
if (isNeg) deg = -deg;
updateSPortValue(appId + (isLon ? 1 : 0), isLon ? "GPS Lon" : "GPS Lat", "", deg, 5);
} else if (appId >= 0x0820 && appId <= 0x082F) {
updateSPortValue(appId, "GPS Alt", "m", raw / 100.0f, 1);
} else if (appId >= 0x0830 && appId <= 0x083F) {
updateSPortValue(appId, "GPS Spd", "km/h", (raw / 1000.0f) * 1.852f, 1);
} else if (appId >= 0x0840 && appId <= 0x084F) {
updateSPortValue(appId, "GPS Kurs", "deg", raw / 100.0f, 1);
  } else if (appId >= 0x0850 && appId <= 0x085F) {
    // FrSky GPS Date/Time (Byte 0 = 1 -> Datum YY-MM-DD, Byte 0 = 0 -> Zeit HH:MM:SS)
    uint8_t b0 = raw & 0xFF;
    uint8_t b1 = (raw >> 8) & 0xFF;
    uint8_t b2 = (raw >> 16) & 0xFF;
    uint8_t b3 = (raw >> 24) & 0xFF;
    if (b0 == 1) {
      // Datum als Dezimalzahl DD.MM (z.B. 19.12)
      float dateVal = b1 + (b2 / 100.0f);
      updateSPortValue(appId, "GPS Datum", "", dateVal, 2);
    } else {
      // Uhrzeit (UTC) als HH.MM
      float timeVal = b3 + (b2 / 100.0f);
      updateSPortValue(appId + 1, "GPS UTC", "", timeVal + 1, 2);
    }
} else if (appId == 0x5114) {
updateSPortValue(appId, "Volt 4", "V", raw / 1000.0f, 2);
} else if (appId == 0x5123) {
updateSPortValue(appId, "Kapazitaet", "mAh", (float)raw, 0);
} else if (appId == 0xF101) {
updateSPortValue(appId, "RSSI", "dB", (float)(raw & 0xFF), 0);
} else if (appId == 0xF104) {
updateSPortValue(appId, "RxBatt", "V", (raw & 0xFF) / 10.0f, 1);
} else {
char hexName[14];
snprintf(hexName, sizeof(hexName), "ID %04X", appId);
updateSPortValue(appId, hexName, "", (float)raw, 0);
}
}
void processSPortSerial() {
  static uint32_t lastPollMs = 0;
  static uint8_t frame[8];
  static uint8_t fIdx = 0;
  static bool stuffed = false;
  static bool skipEchoPhysId = false;

  if (sportActivePoll && (millis() - lastPollMs >= 30)) {
    lastPollMs = millis();
    Serial2.write(0x7E);
    Serial2.write(0x22);
    Serial2.flush();
  }

  while (Serial2.available()) {
    uint8_t b = Serial2.read();

    if (b == 0x7E) {
      fIdx = 0;
      stuffed = false;
      skipEchoPhysId = true; // Nächstes Byte ist die Physical ID (z.B. 0x22) -> überspringen!
      continue;
    }

    if (skipEchoPhysId) {
      skipEchoPhysId = false;
      continue;
    }

    if (b == 0x7D) {
      stuffed = true;
      continue;
    }
    if (stuffed) {
      b ^= 0x20;
      stuffed = false;
    }

    if (fIdx < 8) {
      frame[fIdx++] = b;
      if (fIdx == 8) {
        if (frame[0] == 0x10) {
          uint16_t crcSum = 0;
          for (int i = 0; i < 7; i++) {
            crcSum += frame[i];
            crcSum += (crcSum >> 8);
            crcSum &= 0x00FF;
          }
          if ((0xFF - (uint8_t)crcSum) == frame[7]) {
            uint16_t appId = (uint16_t)frame[1] | ((uint16_t)frame[2] << 8);
            int32_t rawVal = (int32_t)frame[3] |
                             ((int32_t)frame[4] << 8) |
                             ((int32_t)frame[5] << 16) |
                             ((int32_t)frame[6] << 24);
            decodeRealSPortFrame(appId, rawVal);
          }
        }
        fIdx = 0;
      }
    }
  }
}

// =========================================================================
// SERIAL2 & PIN-UMSCHALTUNG
// =========================================================================
void resetMinMax() {
for (auto &item : exItems) {
if (item.active) {
item.minVal = item.value;
item.maxVal = item.value;
}
}
fullRedraw = true;
}


void applySerial2Mode() {
  Serial2.end();
  delay(10);

  pinMode(SPORT_TX_PIN, INPUT);

  if (currentMode == MODE_MONITOR) {
    if (monBaudIdx == 1) {
      gpio_reset_pin((gpio_num_t)JETI_PIN);
      gpio_reset_pin((gpio_num_t)SPORT_TX_PIN);
      Serial2.begin(57600, SERIAL_8N1, JETI_PIN, SPORT_TX_PIN, true);
      gpio_set_pull_mode((gpio_num_t)JETI_PIN, GPIO_PULLDOWN_ONLY);
    } else {
      uint32_t cfg = (monBaudIdx == 3) ? SERIAL_8E2 : SERIAL_8N1;
      bool invert = (monBaudIdx == 3);
      Serial2.begin(monBauds[monBaudIdx], cfg, JETI_PIN, -1, invert);
      gpio_set_pull_mode((gpio_num_t)JETI_PIN, invert ? GPIO_PULLDOWN_ONLY : GPIO_PULLUP_ONLY);
    }
  } else if (currentMode == MODE_SPORT) {
    gpio_reset_pin((gpio_num_t)JETI_PIN);
    gpio_reset_pin((gpio_num_t)SPORT_TX_PIN);
    Serial2.begin(57600, SERIAL_8N1, JETI_PIN, SPORT_TX_PIN, true);
    gpio_set_pull_mode((gpio_num_t)JETI_PIN, GPIO_PULLDOWN_ONLY);
    sportFrameCount = 0;
    sportPage = 0;
    sportAltZeroSet = false;
    for (auto &item : sportItems) item.active = false;
  } else {
    Serial2.begin(JETI_BAUD, SERIAL_8O2, JETI_PIN, -1);
    CLEAR_PERI_REG_MASK(UART_CONF0_REG(2), UART_ERR_WR_MASK);
    gpio_set_pull_mode((gpio_num_t)JETI_PIN, GPIO_PULLUP_ONLY);
  }
}


// =========================================================================
// UI & DISPLAY ZEICHNEN
// =========================================================================
void drawHeader() {
tft.fillRect(0, 0, 320, 28, TFT_NAVY);
tft.setTextColor(TFT_CYAN, TFT_NAVY);
tft.setTextSize(1);
tft.setCursor(6, 10);
tft.print("< MENU");
tft.setTextColor(TFT_WHITE, TFT_NAVY);
tft.setTextSize(2);
tft.setCursor(52, 6);
if (currentMode == MODE_SPORT) tft.print("FRSKY S.PORT");
else                           tft.print(sensorName.data());
tft.fillRoundRect(215, 3, 100, 22, 4, TFT_DARKCYAN);
tft.setTextColor(TFT_WHITE, TFT_DARKCYAN);
tft.setTextSize(1);
tft.setCursor(224, 10);
if (currentMode == MODE_JETIBOX)   tft.print("MODUS: BOX >");
if (currentMode == MODE_TELEMETRY) tft.print("MODUS: EX  >");
if (currentMode == MODE_MINMAX)    tft.print("MODUS: MAX >");
if (currentMode == MODE_MONITOR)   tft.print("MODUS: MON >");
if (currentMode == MODE_SERVO)     tft.print("MODUS: SRV >");
if (currentMode == MODE_SPORT)     tft.print("MODUS: SPT >");
}
void drawJetiBoxButtons() {
const char* labels[4] = {"< LEFT", "DOWN v", "UP ^", "RIGHT >"};
for (int i = 0; i < 4; i++) {
int x = 6 + i * 78;
tft.fillRoundRect(x, 185, 73, 48, 6, TFT_DARKGREY);
tft.drawRoundRect(x, 185, 73, 48, 6, TFT_WHITE);
tft.setTextColor(TFT_WHITE, TFT_DARKGREY);
tft.setTextSize(1);
tft.setCursor(x + 12, 205);
tft.print(labels[i]);
}
}
void drawUI() {
// --- START-SPLASHSCREEN & HAUPTMENÜ ("RC Toolbox V1") ---
if (currentMode == MODE_MENU) {
if (fullRedraw) {
tft.fillScreen(TFT_BLACK);
tft.fillRoundRect(8, 6, 304, 34, 6, TFT_NAVY);
tft.drawRoundRect(8, 6, 304, 34, 6, TFT_CYAN);
tft.setTextColor(TFT_WHITE, TFT_NAVY);
tft.setTextSize(2);
tft.setCursor(64, 15);
tft.print("RC Toolbox V1");
const char* titles[6] = {
"1. JETIBOX",  "2. JETI EX",
"3. MIN/MAX",  "4. MON/SBUS",
"5. SERVO",    "6. S.PORT"
};
const char* subs[6] = {
"Terminal & Tasten", "Live Telemetrie",
"Spitzenwerte",      "UART & 16CH SBUS",
"800-2200us PWM",    "FrSky Poll/Sniff"
};
const uint16_t colors[6] = {
TFT_DARKGREEN, 0x18E3,
TFT_MAROON,    TFT_DARKCYAN,
0x4208,        0x8200
};
for (int i = 0; i < 6; i++) {
int col = i % 2;
int row = i / 2;
int x = 8 + col * 154;
int y = 48 + row * 56;
tft.fillRoundRect(x, y, 148, 50, 6, colors[i]);
tft.drawRoundRect(x, y, 148, 50, 6, TFT_LIGHTGREY);
tft.setTextColor(TFT_WHITE, colors[i]);
tft.setTextSize(2);
tft.setCursor(x + 6, y + 8);
tft.print(titles[i]);
tft.setTextColor(TFT_YELLOW, colors[i]);
tft.setTextSize(1);
tft.setCursor(x + 6, y + 32);
tft.print(subs[i]);
}
tft.drawFastHLine(8, 218, 304, TFT_DARKGREY);
tft.setTextColor(TFT_CYAN, TFT_BLACK);
tft.setTextSize(1);
tft.setCursor(10, 224);
tft.print("L: DATEN (P22)  |  M: SERVO (P27)  |  R: AKKU");
fullRedraw = false;
}
return;
}
static std::array<char, 17> lastLine1{};
static std::array<char, 17> lastLine2{};
static std::array<std::array<char, 24>, MAX_EX_ITEMS> lastExStr{};
static bool tilesDrawn = false;
static uint32_t lastMonCount = 0xFFFFFFFF;
static uint16_t lastSbusDrawn[16] = {0};
static int lastDrawnPulse = -1;
if (fullRedraw) {
tft.fillScreen(TFT_BLACK);
drawHeader();
lastLine1.fill('\0');
lastLine2.fill('\0');
for (auto &s : lastExStr) s.fill('\0');
tilesDrawn = false;
lastMonCount = 0xFFFFFFFF;
lastDrawnPulse = -1;
if (currentMode == MODE_JETIBOX) {
tft.drawRoundRect(10, 36, 300, 76, 6, TFT_GREEN);
drawJetiBoxButtons();
} else if (currentMode == MODE_MINMAX) {
tft.fillRoundRect(220, 205, 92, 28, 5, TFT_MAROON);
tft.setTextColor(TFT_WHITE, TFT_MAROON);
tft.setTextSize(1);
tft.setCursor(235, 215);
tft.print("RESET MIN/MAX");
} else if (currentMode == MODE_MONITOR) {
tft.fillRoundRect(8, 34, 185, 32, 5, TFT_DARKGREEN);
tft.setTextColor(TFT_WHITE, TFT_DARKGREEN);
tft.setTextSize(1);
tft.setCursor(16, 46);
tft.printf("BAUD: %s", monLabels[monBaudIdx]);
tft.fillRoundRect(200, 34, 112, 32, 5, TFT_NAVY);
tft.setTextColor(TFT_WHITE, TFT_NAVY);
tft.setCursor(218, 46);
if (monBaudIdx == 3) tft.print("SBUS: 16 CH");
else                 tft.print(monHexView ? "VIEW: HEX" : "VIEW: ASCII");
if (monBaudIdx == 3) {
tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
for (int ch = 0; ch < 16; ch++) {
int col = ch / 8;
int row = ch % 8;
int x = 8 + col * 156;
int y = 86 + row * 14;
tft.setCursor(x, y + 2);
tft.printf("%2d", ch + 1);
tft.drawRect(x + 18, y + 1, 92, 10, TFT_DARKGREY);
}
} else {
tft.drawRect(8, 92, 304, 108, TFT_LIGHTGREY);
}
uint16_t pCol = monPaused ? TFT_ORANGE : TFT_DARKGREEN;
tft.fillRoundRect(8, 206, 194, 28, 5, pCol);
tft.setTextColor(TFT_WHITE, pCol);
tft.setCursor(45, 216);
tft.print(monPaused ? ">> WEITER (START)" : "|| ANZEIGE STOPP");
tft.fillRoundRect(210, 206, 102, 28, 5, TFT_MAROON);
tft.setTextColor(TFT_WHITE, TFT_MAROON);
tft.setCursor(232, 216);
tft.print("CLEAR LOG");


} else if (currentMode == MODE_SERVO) {
tft.drawRect(20, 95, 280, 24, TFT_WHITE);
tft.fillRoundRect(10, 140, 68, 42, 5, TFT_DARKGREY);
tft.setTextColor(TFT_WHITE, TFT_DARKGREY); tft.setTextSize(2);
tft.setCursor(22, 153); tft.print("-50");
tft.fillRoundRect(86, 140, 68, 42, 5, TFT_DARKGREY);
tft.setCursor(98, 153); tft.print("-10");
tft.fillRoundRect(166, 140, 68, 42, 5, TFT_DARKGREY);
tft.setCursor(178, 153); tft.print("+10");
tft.fillRoundRect(242, 140, 68, 42, 5, TFT_DARKGREY);
tft.setCursor(254, 153); tft.print("+50");
tft.fillRoundRect(10, 192, 144, 40, 5, TFT_DARKCYAN);
tft.setTextColor(TFT_WHITE, TFT_DARKCYAN); tft.setTextSize(1);
tft.setCursor(32, 208); tft.print("MITTE (1500 us)");
tft.fillRoundRect(166, 192, 144, 40, 5, servoSweep ? TFT_DARKGREEN : TFT_NAVY);
tft.setTextColor(TFT_WHITE, servoSweep ? TFT_DARKGREEN : TFT_NAVY);
tft.setCursor(192, 208); tft.print(servoSweep ? "AUTO SWEEP: AN" : "AUTO SWEEP: AUS");

} else if (currentMode == MODE_SPORT) {
tft.fillRoundRect(8, 206, 86, 28, 5, TFT_DARKGREEN);
tft.setTextColor(TFT_WHITE, TFT_DARKGREEN);
tft.setTextSize(1);
tft.setCursor(16, 216);
tft.printf("SEITE %d/3 >", sportPage + 1);
uint16_t pollCol = sportActivePoll ? TFT_DARKCYAN : TFT_NAVY;
tft.fillRoundRect(100, 206, 74, 28, 5, pollCol);
tft.setTextColor(TFT_WHITE, pollCol);
tft.setCursor(110, 216);
tft.print(sportActivePoll ? "POLL: AN" : "SNIFFER");
tft.fillRoundRect(244, 206, 68, 28, 5, TFT_MAROON);
tft.setTextColor(TFT_WHITE, TFT_MAROON);
tft.setCursor(262, 216);
tft.print("RESET");
}
jbUpdated = true;
exUpdated = true;
fullRedraw = false;
}
// --- ANSICHT 1: JETIBOX + KOMPAKT-TELEMETRIE ---
if (currentMode == MODE_JETIBOX) {
if (jbUpdated) {
if (strcmp(jbLine1.data(), lastLine1.data()) != 0 ||
strcmp(jbLine2.data(), lastLine2.data()) != 0) {
tft.setTextColor(TFT_GREEN, TFT_BLACK);
tft.setTextSize(3);
tft.setCursor(18, 46);
tft.printf("%-16s", jbLine1.data());
tft.setCursor(18, 78);
tft.printf("%-16s", jbLine2.data());
strcpy(lastLine1.data(), jbLine1.data());
strcpy(lastLine2.data(), jbLine2.data());
}
jbUpdated = false;
}
if (exUpdated) {
tft.setTextSize(1);
int col = 0, row = 0;
for (int i = 1; i < MAX_EX_ITEMS; i++) {
if (exItems[i].active) {
char lineBuf[24];
if (exItems[i].isTextValue) {
snprintf(lineBuf, sizeof(lineBuf), "%s: %s", exItems[i].label.data(), exItems[i].textVal.data());
} else {
snprintf(lineBuf, sizeof(lineBuf), "%s: %.*f %s", exItems[i].label.data(), exItems[i].decimals, exItems[i].value, exItems[i].unit.data());
}
if (strcmp(lineBuf, lastExStr[i].data()) != 0) {
int x = 12 + col * 150;
int y = 122 + row * 18;
tft.setTextColor(TFT_CYAN, TFT_BLACK);
tft.setCursor(x, y);
tft.printf("%-23s", lineBuf);
strncpy(lastExStr[i].data(), lineBuf, 23);
}
col++;
if (col >= 2) { col = 0; row++; }
if (row >= 3) break;
}
}
exUpdated = false;
}
}
// --- ANSICHT 2: VOLLBILD EX-TELEMETRIE DASHBOARD ---
else if (currentMode == MODE_TELEMETRY && exUpdated) {
int slot = 0;
for (int i = 1; i < MAX_EX_ITEMS; i++) {
if (exItems[i].active) {
int col = slot % 2;
int row = slot / 2;
int x = 8 + col * 154;
int y = 36 + row * 48;
if (!tilesDrawn) {
tft.fillRoundRect(x, y, 148, 42, 4, 0x18E3);
tft.setTextColor(TFT_YELLOW, 0x18E3);
tft.setTextSize(1);
tft.setCursor(x + 6, y + 5);
tft.print(exItems[i].label.data());
}
char valBuf[24];
if (exItems[i].isTextValue) {
snprintf(valBuf, sizeof(valBuf), "%s", exItems[i].textVal.data());
} else {
snprintf(valBuf, sizeof(valBuf), "%.*f %s", exItems[i].decimals, exItems[i].value, exItems[i].unit.data());
}
if (!tilesDrawn || strcmp(valBuf, lastExStr[i].data()) != 0) {
tft.setTextColor(TFT_WHITE, 0x18E3);
tft.setTextSize(2);
tft.setCursor(x + 6, y + 20);
tft.printf("%-11s", valBuf);
strncpy(lastExStr[i].data(), valBuf, 23);
}
slot++;
if (slot >= 8) break;
}
}
if (slot > 0) tilesDrawn = true;
exUpdated = false;
}
// --- ANSICHT 3: MIN / MAX SPITZENWERTE ---
else if (currentMode == MODE_MINMAX && exUpdated) {
tft.setTextSize(1);
int row = 0;
for (int i = 1; i < MAX_EX_ITEMS; i++) {
if (exItems[i].active && !exItems[i].isTextValue) {
int y = 38 + row * 20;
char rowBuf[64];
snprintf(rowBuf, sizeof(rowBuf), "%-9s Akt:%.*f  Min:%.*f  Max:%.*f",
exItems[i].label.data(),
exItems[i].decimals, exItems[i].value,
exItems[i].decimals, exItems[i].minVal,
exItems[i].decimals, exItems[i].maxVal);
tft.setTextColor(TFT_WHITE, TFT_BLACK);
tft.setCursor(6, y);
tft.printf("%-50s", rowBuf);
row++;
if (row >= 8) break;
}
}
exUpdated = false;
}
// --- ANSICHT 4: SERIAL MONITOR PASSTHROUGH & SBUS ---
else if (currentMode == MODE_MONITOR) {
if (monBaudIdx == 3) {
tft.setTextSize(1);
tft.setCursor(10, 72);
tft.setTextColor(TFT_GREEN, TFT_BLACK);
tft.printf("SBUS Frames: %-8lu ", sbusFrameCount);
if (sbusFailsafe) {
tft.setTextColor(TFT_WHITE, TFT_RED);
tft.print(" FAILSAFE! ");
} else if (sbusFrameLost) {
tft.setTextColor(TFT_BLACK, TFT_ORANGE);
tft.print(" FRM LOST  ");
} else {
tft.setTextColor(TFT_CYAN, TFT_BLACK);
tft.print(" SIGNAL OK ");
}
for (int ch = 0; ch < 16; ch++) {
uint16_t raw = constrain(sbusChannels[ch], 172, 1811);
if (lastSbusDrawn[ch] != raw || lastMonCount == 0xFFFFFFFF) {
int col = ch / 8;
int row = ch % 8;
int x = 8 + col * 156;
int y = 86 + row * 14;
int barW = map(raw, 172, 1811, 0, 90);
uint16_t barCol = (ch < 4) ? TFT_CYAN : TFT_GREEN;
if (barW > 0)  tft.fillRect(x + 19, y + 2, barW, 8, barCol);
if (barW < 90) tft.fillRect(x + 19 + barW, y + 2, 90 - barW, 8, TFT_BLACK);
int us = map(raw, 172, 1811, 988, 2012);
tft.setTextColor(TFT_WHITE, TFT_BLACK);
tft.setCursor(x + 114, y + 2);
tft.printf("%4d", us);
lastSbusDrawn[ch] = raw;
}
}
lastMonCount = monByteCount;
return;
}
if (lastMonCount == monByteCount) return;
lastMonCount = monByteCount;
tft.setTextColor(TFT_GREEN, TFT_BLACK);
tft.setTextSize(1);
tft.setCursor(10, 74);
tft.printf("Pin 22 -> USB (115200) | Bytes: %-10lu", monByteCount);
tft.setTextColor(TFT_CYAN, TFT_BLACK);
tft.setTextSize(2);
for (int row = 0; row < 5; row++) {
char lineBuf[26] = {0};
int offset = row * 24;
if (offset < monPreviewLen) {
strncpy(lineBuf, monPreview + offset, 24);
}
tft.setCursor(14, 98 + row * 19);
tft.printf("%-24s", lineBuf);
}
tft.setTextSize(1);
}
// --- ANSICHT 5: SERVOTESTER ---
else if (currentMode == MODE_SERVO) {
if (lastDrawnPulse != servoPulseUs) {
tft.setTextColor(TFT_YELLOW, TFT_BLACK);
tft.setTextSize(3);
tft.setCursor(85, 48);
tft.printf("%4d us", servoPulseUs);
int barW = map(servoPulseUs, 800, 2200, 0, 276);
if (barW > 0)   tft.fillRect(22, 97, barW, 20, TFT_CYAN);
if (barW < 276) tft.fillRect(22 + barW, 97, 276 - barW, 20, TFT_BLACK);
lastDrawnPulse = servoPulseUs;
}
}
// --- ANSICHT 6: FRSKY S.PORT (BIS ZU 24 SENSOREN AUF 3 SEITEN) ---
else if (currentMode == MODE_SPORT) {
static bool sportTileDrawn[MAX_SPORT_ITEMS] = {false};
static std::array<char, 24> lastSportStr[MAX_SPORT_ITEMS]{};
static uint8_t lastDrawnPage = 255;
static uint32_t lastResetCheck = 0xFFFFFFFF;
if (lastDrawnPage != sportPage || sportFrameCount < lastResetCheck) {
for (int i = 0; i < MAX_SPORT_ITEMS; i++) {
sportTileDrawn[i] = false;
lastSportStr[i].fill('\0');
}
lastDrawnPage = sportPage;
}
lastResetCheck = sportFrameCount;
int activeCount = 0;
for (int i = 0; i < MAX_SPORT_ITEMS; i++) {
if (sportItems[i].active) activeCount++;
else sportTileDrawn[i] = false;
}
if (activeCount == 0) {
for (int i = 0; i < MAX_SPORT_ITEMS; i++) {
sportTileDrawn[i] = false;
lastSportStr[i].fill('\0');
}
tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
tft.setTextSize(1);
tft.setCursor(14, 52);
tft.print("S.Port Sensor an Datenbuchse (Pin 22) anschliessen");
tft.setCursor(14, 72);
tft.setTextColor(TFT_CYAN, TFT_BLACK);
tft.printf("Empfangene Frames: %-10lu", sportFrameCount);
return;
}
tft.setTextColor(TFT_GREEN, TFT_BLACK);
tft.setTextSize(1);
tft.setCursor(180, 211);
tft.printf("S:%2d", activeCount);
tft.setCursor(180, 222);
tft.printf("F:%lu", sportFrameCount);
int startIdx = sportPage * 8;
int slot = 0;
int foundIndex = 0;
for (int i = 0; i < MAX_SPORT_ITEMS; i++) {
if (sportItems[i].active) {
if (foundIndex >= startIdx && slot < 8) {
int col = slot % 2;
int row = slot / 2;
int x = 8 + col * 154;
int y = 35 + row * 41;
if (!sportTileDrawn[i]) {
if (slot == 0) {
tft.fillRect(8, 34, 304, 168, TFT_BLACK);
for (int k = 0; k < MAX_SPORT_ITEMS; k++) sportTileDrawn[k] = false;
}
tft.fillRoundRect(x, y, 148, 37, 4, 0x2104);
tft.drawRoundRect(x, y, 148, 37, 4, TFT_DARKGREY);
tft.setTextColor(TFT_ORANGE, 0x2104);
tft.setTextSize(1);
tft.setCursor(x + 6, y + 4);
tft.printf("%2d. %s", foundIndex + 1, sportItems[i].name);
sportTileDrawn[i] = true;
lastSportStr[i].fill('\0');
}
char valBuf[24];
snprintf(valBuf, sizeof(valBuf), "%.*f %s", sportItems[i].decimals, sportItems[i].value, sportItems[i].unit);
if (strcmp(valBuf, lastSportStr[i].data()) != 0) {
tft.setTextColor(TFT_WHITE, 0x2104);
tft.setTextSize(2);
tft.setCursor(x + 6, y + 17);
tft.printf("%-11s", valBuf);
strncpy(lastSportStr[i].data(), valBuf, 23);
}
slot++;
}
foundIndex++;
}
}
}
}
// =========================================================================
// TOUCH-EINGABEN AUSWERTEN
// =========================================================================
void handleTouch() {
static uint32_t lastTouch = 0;
if (!ts.touched() || millis() - lastTouch < 220) return;
TS_Point p = ts.getPoint();
if (p.z < 350) return;
lastTouch = millis();
int x = map(p.x, 200, 3800, 0, 320);
int y = map(p.y, 240, 3800, 0, 240);
// 0. Startbildschirm ("RC Toolbox V1") Kachel-Auswahl
if (currentMode == MODE_MENU) {
if (y >= 46 && y <= 216) {
int col = (x < 160) ? 0 : 1;
int row = (y - 46) / 56;
if (row >= 0 && row < 3) {
int selected = row * 2 + col;
currentMode = (ToolMode)selected;
if (currentMode == MODE_MONITOR) monPaused = false;
applySerial2Mode();
fullRedraw = true;
}
}
return;
}
// 1a. Oben links (< MENU): Zurück zum Startbildschirm
if (x < 55 && y < 32) {
if (currentMode == MODE_SERVO) servoSweep = false;
currentMode = MODE_MENU;
fullRedraw = true;
return;
}
// 1b. Oben rechts (MODUS: ... >): Direkt durch die 6 Arbeitsmodi blättern
if (x > 210 && y < 32) {
ToolMode prevMode = currentMode;
if (prevMode == MODE_SERVO) servoSweep = false;
currentMode = (ToolMode)((currentMode + 1) % 6);
if (currentMode == MODE_MONITOR) monPaused = false;
bool prevSpecial = (prevMode == MODE_MONITOR || prevMode == MODE_SPORT);
    bool currSpecial = (currentMode == MODE_MONITOR || currentMode == MODE_SPORT);
    if (prevSpecial || currSpecial) {
      applySerial2Mode();
    }
    fullRedraw = true;
    return;
  }

  // 2. Modus 1: JetiBox Tasten
  if (currentMode == MODE_JETIBOX && y > 180) {
    if (x < 80)       pendingKey = JETI_KEY_LEFT;
    else if (x < 160) pendingKey = JETI_KEY_DOWN;
    else if (x < 240) pendingKey = JETI_KEY_UP;
    else              pendingKey = JETI_KEY_RIGHT;

    keyHoldUntil = millis() + 150;
  }

  // 3. Modus 3: Min/Max Reset-Button
  if (currentMode == MODE_MINMAX && x > 215 && y > 200) {
    resetMinMax();
  }

  // 4. Modus 4: Serial Monitor & SBUS Buttons
  if (currentMode == MODE_MONITOR) {
    if (y >= 34 && y <= 68) {
      if (x < 196) {
        monBaudIdx = (monBaudIdx + 1) % 4;
        applySerial2Mode();
      } else {
        monHexView = !monHexView;
      }
      fullRedraw = true;
    } else if (y > 200) {
      if (x <= 205) {
        monPaused = !monPaused;
      } else {
        monByteCount = 0;
        monPreviewLen = 0;
        memset(monPreview, 0, sizeof(monPreview));
        sbusFrameCount = 0;
        memset(sbusChannels, 0, sizeof(sbusChannels));
      }
      fullRedraw = true;
    }
  }

  // 5. Modus 5: Servotester Tasten (GPIO 27)
  if (currentMode == MODE_SERVO) {
    if (y >= 140 && y <= 185) {
      servoSweep = false;
      if (x < 80)       setServoMicroseconds(servoPulseUs - 50);
      else if (x < 160) setServoMicroseconds(servoPulseUs - 10);
      else if (x < 240) setServoMicroseconds(servoPulseUs + 10);
      else              setServoMicroseconds(servoPulseUs + 50);
      fullRedraw = true;
    } else if (y > 190) {
      if (x < 160) {
        servoSweep = false;
        setServoMicroseconds(1500);
      } else {
        servoSweep = !servoSweep;
      }
      fullRedraw = true;
    }
  }

  // 6. Modus 6: FrSky S.Port Seiten-Umschalter, Poll/Sniffer & Reset-Button
  if (currentMode == MODE_SPORT && y > 200) {
    if (x < 96) {
      sportPage = (sportPage + 1) % 3;
    } else if (x <= 176) {
      sportActivePoll = !sportActivePoll;
    } else if (x > 240) {
      for (auto &item : sportItems) item.active = false;
      sportFrameCount = 0;
      sportPage = 0;
      sportAltZeroSet = false;
    }
    fullRedraw = true;
  }
}

// =========================================================================
// SETUP & LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(1);

  pinMode(SPORT_TX_PIN, INPUT);
  setupServoPwm();
  setServoMicroseconds(1500);

  Serial2.begin(JETI_BAUD, SERIAL_8O2, JETI_PIN, -1);
  CLEAR_PERI_REG_MASK(UART_CONF0_REG(2), UART_ERR_WR_MASK);
  gpio_set_pull_mode((gpio_num_t)JETI_PIN, GPIO_PULLUP_ONLY);

  drawUI();
}

void loop() {
  if (currentMode == MODE_MENU) {
    // Im Startmenü keine UART-Verarbeitung nötig
  } else if (currentMode == MODE_SPORT) {
    processSPortSerial();
  } else if (currentMode == MODE_MONITOR) {
    processMonitorSerial();
  } else {
    processJetiSerial();
  }

  handleTouch();

  if (currentMode == MODE_SERVO && servoSweep && millis() - lastSweepTick > 25) {
    lastSweepTick = millis();
    int nextPulse = servoPulseUs + servoSweepDir;
    if (nextPulse >= 2100 || nextPulse <= 900) servoSweepDir = -servoSweepDir;
    setServoMicroseconds(nextPulse);
  }

  static uint32_t lastDraw = 0;
  if (millis() - lastDraw > 200) {
    drawUI();
    lastDraw = millis();
  }
}
