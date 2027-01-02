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
#define JETI_PIN 22          // Vorderkante Links: Daten-Bus (Jeti, EX BUS, Monitor, SBUS, S.Port RX)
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
  MODE_EXBUS = 2,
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
std::array<uint16_t, 16> sbusChannels{};
bool sbusFailsafe = false;
bool sbusFrameLost = false;
uint32_t sbusFrameCount = 0;

// --- VARIABLEN SERIAL MONITOR & NMEA GPS ---
const std::array<uint32_t, 5> monBauds = {9600, 57600, 115200, 100000, 125000};
const std::array<const char*, 5> monLabels = {"9600 8N1", "57600 8N1", "115200 8N1", "100k 8E2 (SBUS)", "125k 8N1 (EXBUS)"};

uint8_t monBaudIdx = 2;
bool monHexView = true;
bool monGpsView = true;
uint32_t monByteCount = 0;
std::array<char, 180> monPreview{};
uint8_t monPreviewLen = 0;
bool monPaused = false;
bool monExBusPoll = false; // Solo-Poll im 125k-Monitor (Aus / An)



std::array<char, 16> gpsLat = {"---"};
std::array<char, 16> gpsLon = {"---"};
std::array<char, 12> gpsAlt = {"---"};
std::array<char, 12> gpsSpd = {"---"};
std::array<char, 8> gpsSats = {"0"};
std::array<char, 12> gpsTime = {"--:--:--"};
bool gpsHasFix = false;
uint32_t gpsSentenceCount = 0;

// --- VARIABLEN JETI EX BUS (125000 BAUD 8N1) ---
struct ExBusItem {
  bool active = false;
  std::array<char, 16> label{};
  std::array<char, 8> unit{};
  float value = 0.0f;
  uint8_t decimals = 1;
};


#define MAX_EXBUS_ITEMS 16
std::array<ExBusItem, MAX_EXBUS_ITEMS> exBusItems{};
std::array<char, 17> exBusSensorName = {"JETI EX BUS"};
uint32_t exBusFrameCount = 0;
uint8_t exBusPage = 0;
bool exBusActivePoll = false; // Standard: SNIFFER (kollisionsfrei mit Empfänger)

// --- VARIABLEN FRSKY S.PORT ---
struct SPortSensorItem {
  bool active = false;
  uint16_t dataId = 0;
  std::array<char, 14> name{};
  std::array<char, 6> unit{};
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
  uint8_t decimals = 0;
  uint32_t lastUpdate = 0;
};

#define MAX_EX_ITEMS 32
std::array<ExSensorItem, MAX_EX_ITEMS> exItems{};
std::array<char, 17> sensorName = {"JETI EX"};

std::array<char, 17> jbLine1 = {"Warte auf Jeti.."};
std::array<char, 17> jbLine2 = {"                "};
bool jbUpdated = true;
bool exUpdated = false;
bool fullRedraw = true;
uint8_t exPage = 0;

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
// JETI EX PROTOKOLL PARSER (0x2F & 0x9F + ZWEIERKOMPLEMENT)
// =========================================================================
void parseExPacket(const uint8_t *rawBuf, uint8_t totalLen) {
  if (totalLen < 10) return;

  std::array<uint8_t, 64> exbuf{};
  if (totalLen > exbuf.size()) return;
  memcpy(exbuf.data(), rawBuf, totalLen);

  uint8_t n = totalLen - 1;
  bool isV2 = (exbuf.at(1) == 0x2F || exbuf.at(1) == 0x9F);
  bool isOxs = (isV2 && exbuf.at(3) == 0xDD && exbuf.at(4) == 0x55);

  if (isV2 && !isOxs && exbuf.at(7) != 0x00) {
    const std::array<uint8_t, 4> cryptcode = { 0x52, 0x1C, 0x6C, 0x23 };
    uint8_t key = exbuf.at(7);

    for (uint8_t i = 9; i < n; i++) {
      if (key & 0x02)
        exbuf.at(i) ^= 0x3F;
      exbuf.at(i) = exbuf.at(i) ^ key ^ (cryptcode.at(i % 4) + ((i % 2) ? ((i - 8) & 0xFC) : 0));
    }

    exbuf.at(9) ^= 32;
    if (!(exbuf.at(2) & 0x02))
      exbuf.at(8) ^= 0x3F;
    exbuf.at(8) = exbuf.at(8) ^ key ^ 0x6D;
  }

  uint8_t typeByte = isV2 ? exbuf.at(2) : exbuf.at(1);
  uint8_t packetType = (typeByte >> 6) & 0x03;
  uint8_t startOffset = isV2 ? 8 : 6;

  if (packetType == 0) {
    uint8_t id = exbuf.at(startOffset);
    uint8_t lenName = (exbuf.at(startOffset + 1) >> 3) & 0x1F;
    uint8_t lenUnit = exbuf.at(startOffset + 1) & 0x07;

    if (startOffset + 2 + lenName + lenUnit <= n) {
      if (id == 0) {
        uint8_t copyLen = min((int)lenName, 15);
        memcpy(sensorName.data(), exbuf.data() + startOffset + 2, copyLen);
        sensorName.at(copyLen) = '\0';
      } else if (id < MAX_EX_ITEMS) {
        exItems.at(id).active = true;
        uint8_t lLen = min((int)lenName, 11);
        memcpy(exItems.at(id).label.data(), exbuf.data() + startOffset + 2, lLen);
        exItems.at(id).label.at(lLen) = '\0';

        uint8_t uPos = 0;
        for (uint8_t k = 0; k < lenUnit && uPos < 5; k++) {
          uint8_t ch = exbuf.at(startOffset + 2 + lenName + k);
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
      uint8_t header = exbuf.at(pos++);
      uint8_t id = (header >> 4) & 0x0F;
      uint8_t dataType = header & 0x0F;

      if (id == 0 && pos < n) {
        id = exbuf.at(pos++);
      }

      int32_t rawVal = 0;
      uint8_t decPlaces = 0;
      bool valid = false;
      bool isSpecialText = false;
      std::array<char, 20> specialBuf{};

      if (dataType == 0 && pos < n) {
        uint8_t b0 = exbuf.at(pos++);
        decPlaces = (b0 >> 5) & 0x03;
        rawVal = (int8_t)((b0 & 0x1F) | ((b0 & 0x80) ? 0xE0 : 0x00));
        valid = true;
      } else if (dataType == 1 && pos + 1 < n) {
        uint8_t b0 = exbuf.at(pos++);
        uint8_t b1 = exbuf.at(pos++);
        decPlaces = (b1 >> 5) & 0x03;
        uint16_t u14 = ((uint16_t)(b1 & 0x1F) << 8) | b0;
        if (b1 & 0x80) u14 |= 0xE000;
        rawVal = (int16_t)u14;
        valid = true;
      } else if (dataType == 4 && pos + 2 < n) {
        uint8_t b0 = exbuf.at(pos++);
        uint8_t b1 = exbuf.at(pos++);
        uint8_t b2 = exbuf.at(pos++);
        decPlaces = (b2 >> 5) & 0x03;
        uint32_t u22 = ((uint32_t)(b2 & 0x1F) << 16) | ((uint32_t)b1 << 8) | b0;
        if (b2 & 0x80) u22 |= 0xFFE00000UL;
        rawVal = (int32_t)u22;
        valid = true;
      } else if (dataType == 5 && pos + 2 < n) {
        uint8_t b0 = exbuf.at(pos++);
        uint8_t b1 = exbuf.at(pos++);
        uint8_t b2 = exbuf.at(pos++);
        if (b2 & 0x20) snprintf(specialBuf.data(), specialBuf.size(), "%02d.%02d.%02d", b2 & 0x1F, b1, b0);
        else           snprintf(specialBuf.data(), specialBuf.size(), "%02d:%02d:%02d", b2 & 0x1F, b1, b0);
        isSpecialText = true;
        valid = true;
      } else if (dataType == 8 && pos + 3 < n) {
        uint8_t b0 = exbuf.at(pos++);
        uint8_t b1 = exbuf.at(pos++);
        uint8_t b2 = exbuf.at(pos++);
        uint8_t b3 = exbuf.at(pos++);
        decPlaces = (b3 >> 5) & 0x03;
        uint32_t u30 = ((uint32_t)(b3 & 0x1F) << 24) | ((uint32_t)b2 << 16) | ((uint32_t)b1 << 8) | b0;
        if (b3 & 0x80) u30 |= 0xE0000000UL;
        rawVal = (int32_t)u30;
        valid = true;
      } else if (dataType == 9 && pos + 3 < n) {
        uint8_t b0 = exbuf.at(pos++);
        uint8_t b1 = exbuf.at(pos++);
        uint8_t b2 = exbuf.at(pos++);
        uint8_t b3 = exbuf.at(pos++);
        uint16_t deg = ((uint16_t)(b3 & 0x01) << 8) | b2;
        uint16_t min16 = ((uint16_t)b1 << 8) | b0;
float minDec = min16 / 1000.0f;
bool isLon = (b3 & 0x20);
bool isNeg = (b3 & 0x40);
char dir = isLon ? (isNeg ? 'W' : 'E') : (isNeg ? 'S' : 'N');
snprintf(specialBuf.data(), specialBuf.size(), "%c%d %.2f'", dir, deg, minDec);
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
strncpy(exItems.at(id).textVal.data(), specialBuf.data(), 19);
exItems.at(id).textVal.at(19) = '\0';
} else {
exItems.at(id).isTextValue = false;
float divider = 1.0f;
for (uint8_t d = 0; d < decPlaces; d++) divider *= 10.0f;
exItems.at(id).decimals = decPlaces;
exItems.at(id).value = (float)rawVal / divider;
}
if (exItems.at(id).label.at(0) == '\0') {
snprintf(exItems.at(id).label.data(), exItems.at(id).label.size(), "Wert %d", id);
}
exUpdated = true;
}
}
}
}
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
if (readingEx && exIdx >= 10) {
parseExPacket(exBuf.data(), exIdx);
}
readingText = true;
readingEx = false;
exIdx = 0;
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
if (b == 0x7E) {
if (readingEx && exIdx >= 10) {
parseExPacket(exBuf.data(), exIdx);
}
readingText = false;
readingEx = true;
exIdx = 0;
expectedExLen = 0;
exBuf.at(exIdx++) = b;
continue;
}
if (readingEx) {
if (exIdx == 1 && b == 0x7E) {
continue;
}
if (exIdx < exBuf.size()) {
exBuf.at(exIdx++) = b;
if (exIdx == 2 && b != 0x2F && b != 0x9F) {
expectedExLen = (b & 0x3F) + 2;
} else if (exIdx == 3 && (exBuf.at(1) == 0x2F || exBuf.at(1) == 0x9F)) {
expectedExLen = (b & 0x3F) + 3;
} else if (exIdx == 5 && exBuf.at(1) == 0x2F && exBuf.at(3) == 0xDD && exBuf.at(4) == 0x55) {
expectedExLen = (exBuf.at(2) & 0x3F) + 4;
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
// JETI EX BUS TELEMETRIE PARSER (125000 BAUD 8N1, PASSIV-SNIFFER)
// =========================================================================
void parseExBusTelemetry(const uint8_t *ex, uint8_t len) {
  if (len < 9) return;
  uint8_t typeByte = ex[1];
  uint8_t packetType = (typeByte >> 6) & 0x03;
  uint8_t pos = 7; // Start der Nutzdaten ab Byte 7 (nach 9F/2F, Type, 4B DevID, 00)

  // Typ 0: Klartext-Beschreibungen (00 = Sensorname, 01..0F = Kanalname + Einheit)
  if (packetType == 0 && pos + 2 <= len) {
    uint8_t id = ex[pos];
    uint8_t lenName = (ex[pos + 1] >> 3) & 0x1F;
    uint8_t lenUnit = ex[pos + 1] & 0x07;

    if (pos + 2 + lenName + lenUnit <= len) {
      if (id == 0) {
        uint8_t cLen = min((int)lenName, 15);
        memcpy(exBusSensorName.data(), &ex[pos + 2], cLen);
        exBusSensorName.at(cLen) = '\0';
      } else if (id < MAX_EXBUS_ITEMS) {
        exBusItems.at(id).active = true;
        uint8_t lLen = min((int)lenName, 12);
        memcpy(exBusItems.at(id).label.data(), &ex[pos + 2], lLen);
        exBusItems.at(id).label.at(lLen) = '\0';

        uint8_t uPos = 0;
        for (uint8_t k = 0; k < lenUnit && uPos < 5; k++) {
          uint8_t ch = ex[pos + 2 + lenName + k];
          if (ch == 0xB0) continue; // Grad-Symbol (°) überspringen -> "C"
          if (ch >= 32 && ch <= 126) exBusItems.at(id).unit.at(uPos++) = (char)ch;
        }
        exBusItems.at(id).unit.at(uPos) = '\0';
      }
      exBusFrameCount++;
    }
  }
  // Typ 1: Live-Messwerte (Zweierkomplement wie Jeti EX)
  else if (packetType == 1) {
    while (pos < len) {
      uint8_t header = ex[pos++];
      uint8_t id = (header >> 4) & 0x0F;
      uint8_t dataType = header & 0x0F;
      if (id == 0 && pos < len) id = ex[pos++];

      int32_t rawVal = 0;
      uint8_t decPlaces = 0;
      bool valid = false;

      if (dataType == 0 && pos < len) {
        uint8_t b0 = ex[pos++];
        decPlaces = (b0 >> 5) & 0x03;
        rawVal = (int8_t)((b0 & 0x1F) | ((b0 & 0x80) ? 0xE0 : 0x00));
        valid = true;
      } else if (dataType == 1 && pos + 1 < len) {
        uint8_t b0 = ex[pos++];
        uint8_t b1 = ex[pos++];
        decPlaces = (b1 >> 5) & 0x03;
        uint16_t u14 = ((uint16_t)(b1 & 0x1F) << 8) | b0;
        if (b1 & 0x80) u14 |= 0xE000;
        rawVal = (int16_t)u14;
        valid = true;
      } else if (dataType == 4 && pos + 2 < len) {
        uint8_t b0 = ex[pos++];
        uint8_t b1 = ex[pos++];
        uint8_t b2 = ex[pos++];
        decPlaces = (b2 >> 5) & 0x03;
        uint32_t u22 = ((uint32_t)(b2 & 0x1F) << 16) | ((uint32_t)b1 << 8) | b0;
        if (b2 & 0x80) u22 |= 0xFFE00000UL;
        rawVal = (int32_t)u22;
        valid = true;
      } else if (dataType == 8 && pos + 3 < len) {
        uint8_t b0 = ex[pos++];
        uint8_t b1 = ex[pos++];
        uint8_t b2 = ex[pos++];
        uint8_t b3 = ex[pos++];
        decPlaces = (b3 >> 5) & 0x03;
        uint32_t u30 = ((uint32_t)(b3 & 0x1F) << 24) | ((uint32_t)b2 << 16) | ((uint32_t)b1 << 8) | b0;
        if (b3 & 0x80) u30 |= 0xE0000000UL;
        rawVal = (int32_t)u30;
        valid = true;
      } else {
        break;
      }

      if (valid && id < MAX_EXBUS_ITEMS) {
        exBusItems.at(id).active = true;
        float div = 1.0f;
        for (uint8_t d = 0; d < decPlaces; d++) div *= 10.0f;
        exBusItems.at(id).decimals = decPlaces;
        exBusItems.at(id).value = (float)rawVal / div;
        if (exBusItems.at(id).label.at(0) == '\0') {
          snprintf(exBusItems.at(id).label.data(), exBusItems.at(id).label.size(), "Kanal %d", id);
        }
        exBusFrameCount++;
      }
    }
  }
}
// =========================================================================
// =========================================================================
// ECHTE JETI EX-BUS CRC16 (REFLEKTIERT 0x8408, INIT 0x0000 -> LIEFERT 41 57!)
// =========================================================================
uint16_t calcExBusCrc16(const uint8_t *data, uint8_t len) {
  uint16_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    uint8_t d = data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if ((crc ^ d) & 0x0001) crc = (crc >> 1) ^ 0x8408;
      else                    crc >>= 1;
      d >>= 1;
    }
  }
  return crc;
}

// =========================================================================
// ECHTER TRISTATE-TX FÜR EX-BUS SOLO-POLL (BLOCKIERT DEN SENSOR NICHT!)
// =========================================================================
void sendExBusTristatePoll() {
  uint8_t exBusSync[24] = {
    0x3E, 0x01, 0x18, 0x00, 0x31, 0x10,
    0xDF, 0x2E, 0xDF, 0x2E, 0xDF, 0x2E, 0xDF, 0x2E,
    0xDF, 0x2E, 0xDF, 0x2E, 0xDF, 0x2E, 0xDF, 0x2E,
    0x00, 0x00
  };
  uint16_t crcSync = calcExBusCrc16(exBusSync, 22);
  exBusSync[22] = crcSync & 0xFF;
  exBusSync[23] = (crcSync >> 8) & 0xFF;

  uint8_t exBusPoll[8] = { 0x3D, 0x01, 0x08, 0x00, 0x3A, 0x00, 0x00, 0x00 };
  uint16_t crcPoll = calcExBusCrc16(exBusPoll, 6);
  exBusPoll[6] = crcPoll & 0xFF;
  exBusPoll[7] = (crcPoll >> 8) & 0xFF;

  // 1. GPIO 17 kurz auf HIGH und mit UART2-TX verbinden
  gpio_set_direction((gpio_num_t)SPORT_TX_PIN, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)SPORT_TX_PIN, 1);
  delayMicroseconds(50);
  gpio_matrix_out(SPORT_TX_PIN, U2TXD_OUT_IDX, false, false);

  // 2. Sync (0x3E) + Telemetrie-Request (0x3D) senden (dauert ~2,6 ms)
  Serial2.write(exBusSync, sizeof(exBusSync));
  Serial2.flush();
  delayMicroseconds(200);
  Serial2.write(exBusPoll, sizeof(exBusPoll));
  Serial2.flush();

  // 3. GPIO 17 SOFORT wieder komplett hochohmig (Tristate / Input) schalten,
  //    bevor der Sensor nach 2000 us mit seiner 3B-Antwort beginnt!
  gpio_matrix_out(SPORT_TX_PIN, SIG_GPIO_OUT_IDX, false, false);
  gpio_set_direction((gpio_num_t)SPORT_TX_PIN, GPIO_MODE_INPUT);
  gpio_set_pull_mode((gpio_num_t)SPORT_TX_PIN, GPIO_FLOATING);

  // Eigenes Echo aus dem RX-Puffer leeren
  while (Serial2.available()) Serial2.read();
}

void processExBusSerial() {
  static std::array<uint8_t, 64> ebBuf{};
  static uint8_t ebIdx = 0;
  static uint8_t expectedLen = 0;
  static uint32_t lastExBusPollMs = 0;

  if (exBusActivePoll && (millis() - lastExBusPollMs >= 20)) {
    lastExBusPollMs = millis();

    // 1. Gültiges 8-Kanal EX-Bus-Sync-Paket (0x3E, 24 Bytes mit echter CRC16)
    uint8_t exBusSync[24] = {
      0x3E, 0x01, 0x18, 0x00, 0x31, 0x10,
      0xDF, 0x2E, 0xDF, 0x2E, 0xDF, 0x2E, 0xDF, 0x2E,
      0xDF, 0x2E, 0xDF, 0x2E, 0xDF, 0x2E, 0xDF, 0x2E,
      0x00, 0x00
    };
    uint16_t crcSync = calcExBusCrc16(exBusSync, 22);
    exBusSync[22] = crcSync & 0xFF;        // Low-Byte zuerst!
    exBusSync[23] = (crcSync >> 8) & 0xFF; // High-Byte danach

    // 2. Gültiger EX-Bus Telemetrie-Poll (0x3D, 8 Bytes mit echter CRC16)
    uint8_t exBusPoll[8] = { 0x3D, 0x01, 0x08, 0x00, 0x3A, 0x00, 0x00, 0x00 };
    uint16_t crcPoll = calcExBusCrc16(exBusPoll, 6);
    exBusPoll[6] = crcPoll & 0xFF;
    exBusPoll[7] = (crcPoll >> 8) & 0xFF;

    Serial2.write(exBusSync, sizeof(exBusSync));
    Serial2.flush();
    delayMicroseconds(200); // Direkt innerhalb des 4-ms-Fensters von exbus.cpp!
    Serial2.write(exBusPoll, sizeof(exBusPoll));
    Serial2.flush();
  }



  while (Serial2.available()) {
    uint8_t b = Serial2.read();


    // EX Bus Slave-Antwort beginnt immer mit 0x3B 0x01
    if (ebIdx == 0) {
      if (b == 0x3B) {
        ebBuf.at(ebIdx++) = b;
        expectedLen = 0;
      }
      continue;
    }

    if (ebIdx == 1) {
      if (b == 0x01) {
        ebBuf.at(ebIdx++) = b;
      } else {
        ebIdx = (b == 0x3B) ? 1 : 0;
      }
      continue;
    }

    ebBuf.at(ebIdx++) = b;

     if (ebIdx == 3) {
      expectedLen = b; // Gesamtlänge inklusive 0x3B-Header & 2B-CRC (0x1C = 28 Bytes!)
      if (expectedLen > ebBuf.size() || expectedLen < 12) {
        ebIdx = 0;
        continue;
      }
    }

    if (expectedLen > 0 && ebIdx >= expectedLen) {
      // Tag 0x3A = Telemetrie-Block; Byte 6 = 0x9F oder 0x2F (eingebettetes EX-Frame)
      if (ebBuf.at(4) == 0x3A && (ebBuf.at(6) == 0x9F || ebBuf.at(6) == 0x2F)) {
        uint8_t exLen = ebBuf.at(5);
        if (exLen > 8 && exLen + 8 <= expectedLen) {
          parseExBusTelemetry(&ebBuf.at(6), exLen - 1);
        }
      }
      ebIdx = 0;
      expectedLen = 0;
    }
  }
}


// =========================================================================
// NMEA GPS PARSER (FÜR 9600 8N1 IM MONITOR)
// =========================================================================
void parseNmeaLine(char* line) {
bool isGGA = (strncmp(line, "$GPGGA", 6) == 0 || strncmp(line, "$GNGGA", 6) == 0);
bool isRMC = (strncmp(line, "$GPRMC", 6) == 0 || strncmp(line, "$GNRMC", 6) == 0);
if (!isGGA && !isRMC) return;
gpsSentenceCount++;
std::array<char*, 16> fields{};
int count = 0;
char* ptr = line;
fields.at(count++) = ptr;
while (*ptr && count < 16) {
if (*ptr == ',' || *ptr == '*') {
*ptr = '\0';
fields.at(count++) = ptr + 1;
}
ptr++;
}
auto formatCoord = [](const char* raw, const char* dir, char* out, size_t maxLen) {
if (!raw || strlen(raw) < 4 || !dir || !(*dir)) return;
double val = atof(raw);
int deg = (int)(val / 100.0);
double min = val - (deg * 100.0);
double decDeg = deg + (min / 60.0);
if (*dir == 'S' || *dir == 'W') decDeg = -decDeg;
snprintf(out, maxLen, "%.5f %c", fabs(decDeg), *dir);
};
if (isGGA && count >= 10) {
if (fields.at(1) && strlen(fields.at(1)) >= 6) {
snprintf(gpsTime.data(), gpsTime.size(), "%.2s:%.2s:%.2s", fields.at(1), fields.at(1) + 2, fields.at(1) + 4);
}
int fix = fields.at(6) ? atoi(fields.at(6)) : 0;
gpsHasFix = (fix > 0);
if (fields.at(7) && *(fields.at(7))) {
strncpy(gpsSats.data(), fields.at(7), gpsSats.size() - 1);
gpsSats.back() = '\0';
}
if (gpsHasFix) {
formatCoord(fields.at(2), fields.at(3), gpsLat.data(), gpsLat.size());
formatCoord(fields.at(4), fields.at(5), gpsLon.data(), gpsLon.size());
if (fields.at(9) && *(fields.at(9))) {
snprintf(gpsAlt.data(), gpsAlt.size(), "%s m", fields.at(9));
}
}
} else if (isRMC && count >= 8) {
if (fields.at(1) && strlen(fields.at(1)) >= 6) {
snprintf(gpsTime.data(), gpsTime.size(), "%.2s:%.2s:%.2s", fields.at(1), fields.at(1) + 2, fields.at(1) + 4);
}
if (fields.at(2) && *(fields.at(2)) == 'A') {
gpsHasFix = true;
formatCoord(fields.at(3), fields.at(4), gpsLat.data(), gpsLat.size());
formatCoord(fields.at(5), fields.at(6), gpsLon.data(), gpsLon.size());
if (fields.at(7) && *(fields.at(7))) {
float kmh = atof(fields.at(7)) * 1.852f;
snprintf(gpsSpd.data(), gpsSpd.size(), "%.1f km/h", kmh);
}
} else if (fields.at(2) && *(fields.at(2)) == 'V') {
gpsHasFix = false;
}
}
}
// =========================================================================
// SERIAL MONITOR & SBUS DECODER
// =========================================================================
void processMonitorSerial() {
  static std::array<uint8_t, 25> sbusBuf{};
  static uint8_t sbusIdx = 0;
  static uint32_t lastSbusByteMs = 0;
  static uint32_t lastMonPollMs = 0;

  if (!monPaused && monBaudIdx == 4 && monExBusPoll && (millis() - lastMonPollMs >= 25)) {
    lastMonPollMs = millis();
    sendExBusTristatePoll();
  }

  while (Serial2.available()) {

uint8_t b = Serial2.read();
if (monPaused) continue;
Serial.write(b);
monByteCount++;
if (monBaudIdx == 0) {
static std::array<char, 96> nmeaBuf{};
static uint8_t nmeaIdx = 0;
if (b == '$') {
nmeaIdx = 0;
nmeaBuf.at(nmeaIdx++) = '$';
} else if (nmeaIdx > 0) {
if (b == '\r' || b == '\n') {
nmeaBuf.at(nmeaIdx) = '\0';
parseNmeaLine(nmeaBuf.data());
nmeaIdx = 0;
} else if (nmeaIdx < nmeaBuf.size() - 1) {
nmeaBuf.at(nmeaIdx++) = (char)b;
} else {
nmeaIdx = 0;
}
}
}
if (monBaudIdx == 3) {
if (millis() - lastSbusByteMs > 4) sbusIdx = 0;
lastSbusByteMs = millis();
if (sbusIdx == 0 && b != 0x0F) {
} else if (sbusIdx < 25) {
sbusBuf.at(sbusIdx++) = b;
if (sbusIdx == 25) {
sbusIdx = 0;
if (sbusBuf.at(0) == 0x0F && (sbusBuf.at(24) == 0x00 || (sbusBuf.at(24) & 0x0F) == 0x04)) {
sbusChannels.at(0)  = ((sbusBuf.at(1)       | sbusBuf.at(2)  << 8) & 0x07FF);
sbusChannels.at(1)  = ((sbusBuf.at(2)  >> 3 | sbusBuf.at(3)  << 5) & 0x07FF);
sbusChannels.at(2)  = ((sbusBuf.at(3)  >> 6 | sbusBuf.at(4)  << 2 | sbusBuf.at(5) << 10) & 0x07FF);
sbusChannels.at(3)  = ((sbusBuf.at(5)  >> 1 | sbusBuf.at(6)  << 7) & 0x07FF);
sbusChannels.at(4)  = ((sbusBuf.at(6)  >> 4 | sbusBuf.at(7)  << 4) & 0x07FF);
sbusChannels.at(5)  = ((sbusBuf.at(7)  >> 7 | sbusBuf.at(8)  << 1 | sbusBuf.at(9) << 9) & 0x07FF);
sbusChannels.at(6)  = ((sbusBuf.at(9)  >> 2 | sbusBuf.at(10) << 6) & 0x07FF);
sbusChannels.at(7)  = ((sbusBuf.at(10) >> 5 | sbusBuf.at(11) << 3) & 0x07FF);
sbusChannels.at(8)  = ((sbusBuf.at(12)      | sbusBuf.at(13) << 8) & 0x07FF);
sbusChannels.at(9)  = ((sbusBuf.at(13) >> 3 | sbusBuf.at(14) << 5) & 0x07FF);
sbusChannels.at(10) = ((sbusBuf.at(14) >> 6 | sbusBuf.at(15) << 2 | sbusBuf.at(16) << 10) & 0x07FF);
sbusChannels.at(11) = ((sbusBuf.at(16) >> 1 | sbusBuf.at(17) << 7) & 0x07FF);
sbusChannels.at(12) = ((sbusBuf.at(17) >> 4 | sbusBuf.at(18) << 4) & 0x07FF);
sbusChannels.at(13) = ((sbusBuf.at(18) >> 7 | sbusBuf.at(19) << 1 | sbusBuf.at(20) << 9) & 0x07FF);
sbusChannels.at(14) = ((sbusBuf.at(20) >> 2 | sbusBuf.at(21) << 6) & 0x07FF);
sbusChannels.at(15) = ((sbusBuf.at(21) >> 5 | sbusBuf.at(22) << 3) & 0x07FF);
sbusFrameLost = (sbusBuf.at(23) & 0x04) != 0;
sbusFailsafe  = (sbusBuf.at(23) & 0x08) != 0;
sbusFrameCount++;
}
}
}
}
if (monPreviewLen > 120) {
memmove(monPreview.data(), monPreview.data() + 24, monPreviewLen - 24);
monPreviewLen -= 24;
monPreview.at(monPreviewLen) = '\0';
}
if (monHexView) {
std::array<char, 5> hexStr{};
snprintf(hexStr.data(), hexStr.size(), "%02X ", b);
if (monPreviewLen + 3 < monPreview.size()) {
strcat(monPreview.data(), hexStr.data());
monPreviewLen += 3;
}
} else {
char c = (b >= 32 && b <= 126) ? (char)b : '.';
if (monPreviewLen + 1 < monPreview.size()) {
monPreview.at(monPreviewLen++) = c;
monPreview.at(monPreviewLen) = '\0';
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
if (sportItems.at(i).active &&
sportItems.at(i).dataId == dataId &&
strcmp(sportItems.at(i).name.data(), name) == 0) {
sportItems.at(i).value = val;
return;
}
if (!sportItems.at(i).active && freeSlot == -1) freeSlot = i;
}
if (freeSlot != -1) {
sportItems.at(freeSlot).active = true;
sportItems.at(freeSlot).dataId = dataId;
strncpy(sportItems.at(freeSlot).name.data(), name, 13);
sportItems.at(freeSlot).name.at(13) = '\0';
strncpy(sportItems.at(freeSlot).unit.data(), unit, 5);
sportItems.at(freeSlot).unit.at(5) = '\0';
sportItems.at(freeSlot).value = val;
sportItems.at(freeSlot).decimals = dec;
}
}
void decodeRealSPortFrame(uint16_t appId, int32_t raw) {
sportFrameCount++;
if (appId >= 0x0850 && appId <= 0x085F) {
uint8_t b0 = raw & 0xFF;
uint8_t b1 = (raw >> 8) & 0xFF;
uint8_t b2 = (raw >> 16) & 0xFF;
uint8_t b3 = (raw >> 24) & 0xFF;
if (b0 == 1 && b1 <= 31 && b2 <= 12) {
float dateVal = b1 + (b2 / 100.0f);
updateSPortValue(0x0850, "GPS Datum", "", dateVal, 2);
} else if (b0 == 0 && b3 <= 23 && b2 <= 59 && b1 <= 59) {
float timeVal = b3 + (b2 / 100.0f);
updateSPortValue(0x0851, "GPS UTC", "", timeVal, 2);
}
return;
}
if (appId >= 0x0800 && appId <= 0x080F) {
bool isLon = (raw & 0x80000000) != 0;
bool isNeg = (raw & 0x40000000) != 0;
uint32_t val = raw & 0x3FFFFFFF;
float deg = val / 600000.0f;
if (isNeg) deg = -deg;
updateSPortValue(isLon ? 0x0801 : 0x0800, isLon ? "GPS Lon" : "GPS Lat", "", deg, 5);
} else if (appId >= 0x0820 && appId <= 0x082F) {
updateSPortValue(0x0820, "GPS Alt", "m", raw / 100.0f, 1);
} else if (appId >= 0x0830 && appId <= 0x083F) {
updateSPortValue(0x0830, "GPS Spd", "km/h", (raw / 1000.0f) * 1.852f, 1);
} else if (appId >= 0x0840 && appId <= 0x084F) {
updateSPortValue(0x0840, "GPS Kurs", "deg", raw / 100.0f, 1);
} else if (appId == 0x5100) {
updateSPortValue(0x5100, "GPS Sats", "", (float)raw, 0);
} else if (appId == 0x5101) {
updateSPortValue(0x5101, "GPS PDOP", "", raw / 100.0f, 2);
} else if (appId == 0x5102) {
updateSPortValue(0x5102, "Home Kurs", "deg", raw / 100.0f, 0);
} else if (appId == 0x5103) {
updateSPortValue(0x5103, "Home Dist", "m", (float)raw, 0);
} else if (appId == 0x5104) {
updateSPortValue(0x5104, "Strecke", "m", (float)raw, 0);
} else if (appId >= 0x0100 && appId <= 0x010F) {
float rawMeters = raw / 100.0f;
if (!sportAltZeroSet) { sportAltZeroVal = rawMeters; sportAltZeroSet = true; }
updateSPortValue(0x0100, "Hoehe", "m", rawMeters - sportAltZeroVal, 1);
} else if (appId >= 0x0110 && appId <= 0x011F) {
updateSPortValue(0x0110, "Vario", "m/s", raw / 100.0f, 2);
} else if (appId >= 0x0200 && appId <= 0x020F) {
updateSPortValue(0x0200, "Strom", "A", raw / 10.0f, 2);
} else if (appId >= 0x0210 && appId <= 0x021F) {
updateSPortValue(0x0210, "Volt 1", "V", raw / 100.0f, 2);
} else if (appId >= 0x0400 && appId <= 0x040F) {
updateSPortValue(0x0400, "Temp 1", "C", (float)raw, 1);
} else if (appId >= 0x0410 && appId <= 0x041F) {
updateSPortValue(0x0410, "Temp 2", "C", (float)raw, 1);
} else if (appId >= 0x0500 && appId <= 0x050F) {
updateSPortValue(0x0500, "RPM", "rpm", (float)raw, 0);
} else if (appId >= 0x0600 && appId <= 0x060F) {
updateSPortValue(0x0600, "Fuel", "%", (float)raw, 0);
} else if (appId >= 0x0700 && appId <= 0x070F) {
updateSPortValue(0x0700, "Acc X", "g", raw / 100.0f, 2);
} else if (appId >= 0x0710 && appId <= 0x071F) {
updateSPortValue(0x0710, "Acc Y", "g", raw / 100.0f, 2);
} else if (appId >= 0x0720 && appId <= 0x072F) {
updateSPortValue(0x0720, "Acc Z", "g", raw / 100.0f, 2);
} else if (appId >= 0x0900 && appId <= 0x090F) {
updateSPortValue(0x0900, "A3 Volt", "V", raw / 100.0f, 2);
} else if (appId >= 0x0910 && appId <= 0x091F) {
updateSPortValue(0x0910, "A4 Volt", "V", raw / 100.0f, 2);
} else if (appId >= 0x0A00 && appId <= 0x0A0F) {
updateSPortValue(0x0A00, "Airspeed", "km/h", (raw / 10.0f) * 1.852f, 1);
} else if (appId >= 0x0A10 && appId <= 0x0A1F) {
updateSPortValue(0x0A10, "Fuel Qty", "%", (float)raw, 0);
} else if (appId == 0x5113) {
updateSPortValue(0x5113, "Volt 3", "V", raw / 1000.0f, 2);
} else if (appId == 0x5114) {
updateSPortValue(0x5114, "Volt 4", "V", raw / 1000.0f, 2);
} else if (appId == 0x5120) {
updateSPortValue(0x5120, "Pitch", "deg", raw / 100.0f, 1);
} else if (appId == 0x5121) {
updateSPortValue(0x5121, "Roll", "deg", raw / 100.0f, 1);
} else if (appId == 0x5122) {
updateSPortValue(0x5122, "Yaw", "deg", raw / 100.0f, 1);
} else if (appId == 0x5123) {
updateSPortValue(0x5123, "Kapazitaet", "mAh", fabsf((float)raw), 0);
} else if (appId == 0x5143) {
uint8_t b1 = (raw >> 8) & 0xFF;
uint8_t b2 = (raw >> 16) & 0xFF;
float dateVal = b1 + (b2 / 100.0f);
updateSPortValue(0x5143, "GPS Datum", "", dateVal, 2);
} else if (appId == 0xF101) {
updateSPortValue(0xF101, "RSSI", "dB", (float)(raw & 0xFF), 0);
} else if (appId == 0xF104) {
updateSPortValue(0xF104, "RxBatt", "V", (raw & 0xFF) / 10.0f, 1);
}
}
void processSPortSerial() {
static uint32_t lastPollMs = 0;
static uint8_t pollToggle = 0;
static std::array<uint8_t, 8> frame{};
static uint8_t fIdx = 0;
static bool stuffed = false;
static bool skipEchoPhysId = false;
if (sportActivePoll && (millis() - lastPollMs >= 20)) {
lastPollMs = millis();
uint8_t physId = (pollToggle == 0) ? 0x83 : 0x22;
pollToggle ^= 1;
Serial2.write(0x7E);
Serial2.write(physId);
Serial2.flush();
}
while (Serial2.available()) {
uint8_t b = Serial2.read();
if (b == 0x7E) {
fIdx = 0;
stuffed = false;
skipEchoPhysId = true;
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
frame.at(fIdx++) = b;
if (fIdx == 8) {
if (frame.at(0) == 0x10) {
uint16_t crcSum = 0;
for (int i = 0; i < 7; i++) {
crcSum += frame.at(i);
crcSum += (crcSum >> 8);
crcSum &= 0x00FF;
}
if ((0xFF - (uint8_t)crcSum) == frame.at(7)) {
uint16_t appId = (uint16_t)frame.at(1) | ((uint16_t)frame.at(2) << 8);
int32_t rawVal = (int32_t)frame.at(3) |
((int32_t)frame.at(4) << 8) |
((int32_t)frame.at(5) << 16) |
((int32_t)frame.at(6) << 24);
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
void applySerial2Mode() {
Serial2.end();
delay(10);
gpio_matrix_out(SPORT_TX_PIN, SIG_GPIO_OUT_IDX, false, false);
gpio_reset_pin((gpio_num_t)SPORT_TX_PIN);
gpio_set_direction((gpio_num_t)SPORT_TX_PIN, GPIO_MODE_INPUT);
gpio_set_pull_mode((gpio_num_t)SPORT_TX_PIN, GPIO_FLOATING);


  if (currentMode == MODE_MONITOR) {
    uint32_t cfg = (monBaudIdx == 3) ? SERIAL_8E2 : SERIAL_8N1;
    bool invert = (monBaudIdx == 3);
    int txPin = (monBaudIdx == 4) ? SPORT_TX_PIN : -1;
    Serial2.begin(monBauds.at(monBaudIdx), cfg, JETI_PIN, txPin, invert);
    if (monBaudIdx == 4) {
      gpio_matrix_out(SPORT_TX_PIN, SIG_GPIO_OUT_IDX, false, false);
      gpio_set_direction((gpio_num_t)SPORT_TX_PIN, GPIO_MODE_INPUT);
      gpio_set_pull_mode((gpio_num_t)SPORT_TX_PIN, GPIO_FLOATING);
    }
    gpio_set_pull_mode((gpio_num_t)JETI_PIN, invert ? GPIO_PULLDOWN_ONLY : GPIO_PULLUP_ONLY);


  } else if (currentMode == MODE_EXBUS) {
    // UART2 mit TX-FIFO auf SPORT_TX_PIN starten, aber GPIO 17 sofort hochohmig entkoppeln!
    Serial2.begin(125000, SERIAL_8N1, JETI_PIN, SPORT_TX_PIN, false);
    gpio_matrix_out(SPORT_TX_PIN, SIG_GPIO_OUT_IDX, false, false);
    gpio_set_direction((gpio_num_t)SPORT_TX_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)SPORT_TX_PIN, GPIO_FLOATING);

    gpio_set_pull_mode((gpio_num_t)JETI_PIN, GPIO_PULLUP_ONLY);
    exBusFrameCount = 0;
    exBusPage = 0;
    for (auto &item : exBusItems) item.active = false;
  }



else if (currentMode == MODE_SPORT) {
gpio_reset_pin((gpio_num_t)JETI_PIN);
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
if (currentMode == MODE_SPORT)      tft.print("FRSKY S.PORT");
else if (currentMode == MODE_EXBUS) tft.print(exBusSensorName.data());
else                                tft.print(sensorName.data());
tft.fillRoundRect(215, 3, 100, 22, 4, TFT_DARKCYAN);
tft.setTextColor(TFT_WHITE, TFT_DARKCYAN);
tft.setTextSize(1);
tft.setCursor(224, 10);
if (currentMode == MODE_JETIBOX)   tft.print("MODUS: BOX >");
if (currentMode == MODE_TELEMETRY) tft.print("MODUS: EX  >");
if (currentMode == MODE_EXBUS)     tft.print("MODUS: EXB >");
if (currentMode == MODE_MONITOR)   tft.print("MODUS: MON >");
if (currentMode == MODE_SERVO)     tft.print("MODUS: SRV >");
if (currentMode == MODE_SPORT)     tft.print("MODUS: SPT >");
}
void drawJetiBoxButtons() {
const std::array<const char*, 4> labels = {"< LEFT", "DOWN v", "UP ^", "RIGHT >"};
for (int i = 0; i < 4; i++) {
int x = 6 + i * 78;
tft.fillRoundRect(x, 185, 73, 48, 6, TFT_DARKGREY);
tft.drawRoundRect(x, 185, 73, 48, 6, TFT_WHITE);
tft.setTextColor(TFT_WHITE, TFT_DARKGREY);
tft.setTextSize(1);
tft.setCursor(x + 12, 205);
tft.print(labels.at(i));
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

      const std::array<const char*, 6> titles = {
        "1. JETIBOX",  "2. JETI EX",
        "3. EX BUS",    "4. MON/SBUS",
        "5. SERVO",    "6. S.PORT"
      };
      const std::array<const char*, 6> subs = {
        "Terminal & Tasten", "Live Telemetrie",
        "PowerBox Telemetr", "UART, GPS & SBUS",
        "800-2200us PWM",    "FrSky Poll/Sniff"
      };
      const std::array<uint16_t, 6> colors = {
        TFT_DARKGREEN, 0x18E3,
        0x3800,        TFT_DARKCYAN,
        0x4208,        0x8200
      };

      for (int i = 0; i < 6; i++) {
        int col = i % 2;
        int row = i / 2;
        int x = 8 + col * 154;
        int y = 48 + row * 56;

        tft.fillRoundRect(x, y, 148, 50, 6, colors.at(i));
        tft.drawRoundRect(x, y, 148, 50, 6, TFT_LIGHTGREY);

        tft.setTextColor(TFT_WHITE, colors.at(i));
        tft.setTextSize(2);
        tft.setCursor(x + 6, y + 8);
        tft.print(titles.at(i));

        tft.setTextColor(TFT_YELLOW, colors.at(i));
        tft.setTextSize(1);
        tft.setCursor(x + 6, y + 32);
        tft.print(subs.at(i));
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
  static std::array<uint16_t, 16> lastSbusDrawn{};
  static int lastDrawnPulse = -1;

  // --- EINMALIGE STATISCHE RAHMEN & BUTTONS BEI SEITENWECHSEL ---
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
    } else if (currentMode == MODE_TELEMETRY) {
      tft.fillRoundRect(8, 206, 110, 28, 5, TFT_DARKGREEN);
      tft.setTextColor(TFT_WHITE, TFT_DARKGREEN);
      tft.setTextSize(1);
      tft.setCursor(20, 216);
      tft.printf("SEITE %d/2 >", exPage + 1);

  } else if (currentMode == MODE_EXBUS) {
    tft.fillRoundRect(8, 206, 86, 28, 5, TFT_DARKGREEN);
    tft.setTextColor(TFT_WHITE, TFT_DARKGREEN);
    tft.setTextSize(1);
    tft.setCursor(16, 216);
    tft.printf("SEITE %d/2 >", exBusPage + 1);

    uint16_t ebCol = exBusActivePoll ? TFT_DARKCYAN : TFT_NAVY;
    tft.fillRoundRect(100, 206, 74, 28, 5, ebCol);
    tft.setTextColor(TFT_WHITE, ebCol);
    tft.setCursor(110, 216);
    tft.print(exBusActivePoll ? "POLL: AN" : "SNIFFER");

    tft.fillRoundRect(244, 206, 68, 28, 5, TFT_MAROON);
    tft.setTextColor(TFT_WHITE, TFT_MAROON);
    tft.setCursor(262, 216);
    tft.print("RESET");

    } else if (currentMode == MODE_MONITOR) {
      tft.fillRoundRect(8, 34, 185, 32, 5, TFT_DARKGREEN);
      tft.setTextColor(TFT_WHITE, TFT_DARKGREEN);
      tft.setTextSize(1);
      tft.setCursor(16, 46);
      tft.printf("BAUD: %s", monLabels.at(monBaudIdx));

      tft.fillRoundRect(200, 34, 112, 32, 5, TFT_NAVY);
      tft.setTextColor(TFT_WHITE, TFT_NAVY);
      tft.setCursor(216, 46);
    if (monBaudIdx == 3)                    tft.print("SBUS: 16 CH");
    else if (monBaudIdx == 0 && monGpsView) tft.print("VIEW: GPS >");
    else if (monBaudIdx == 4 && monExBusPoll) tft.print("EXB POLL:AN");
    else                                    tft.print(monHexView ? "VIEW: HEX >" : "VIEW: ASC >");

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
      } else if (monBaudIdx == 0 && monGpsView) {
        const std::array<const char*, 4> gLabels = {"BREITENGRAD (LAT)", "LAENGENGRAD (LON)", "HOEHE (ALT)", "SPEED / UTC"};
        for (int k = 0; k < 4; k++) {
          int x = 8 + (k % 2) * 154;
          int y = 92 + (k / 2) * 54;
          tft.fillRoundRect(x, y, 148, 48, 4, 0x18E3);
          tft.setTextColor(TFT_YELLOW, 0x18E3);
          tft.setTextSize(1);
          tft.setCursor(x + 6, y + 5);
          tft.print(gLabels.at(k));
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
        if (exItems.at(i).active) {
          std::array<char, 24> lineBuf{};
          if (exItems.at(i).isTextValue) {
            snprintf(lineBuf.data(), lineBuf.size(), "%s: %s", exItems.at(i).label.data(), exItems.at(i).textVal.data());
          } else {
            snprintf(lineBuf.data(), lineBuf.size(), "%s: %.*f %s", exItems.at(i).label.data(), exItems.at(i).decimals, exItems.at(i).value, exItems.at(i).unit.data());
          }

          if (strcmp(lineBuf.data(), lastExStr.at(i).data()) != 0) {
            int x = 12 + col * 150;
            int y = 122 + row * 18;
            tft.setTextColor(TFT_CYAN, TFT_BLACK);
            tft.setCursor(x, y);
            tft.printf("%-23s", lineBuf.data());
            strncpy(lastExStr.at(i).data(), lineBuf.data(), 23);
          }

          col++;
          if (col >= 2) { col = 0; row++; }
          if (row >= 3) break;
        }
      }
      exUpdated = false;
    }
  }

  // --- ANSICHT 2: VOLLBILD EX-TELEMETRIE DASHBOARD (2 SEITEN À 8 KACHELN) ---
  else if (currentMode == MODE_TELEMETRY && exUpdated) {
    int startIdx = exPage * 8;
    int slot = 0;
    int foundIndex = 0;

    for (int i = 1; i < MAX_EX_ITEMS; i++) {
      if (exItems.at(i).active) {
        if (foundIndex >= startIdx && slot < 8) {
          int col = slot % 2;
          int row = slot / 2;
          int x = 8 + col * 154;
          int y = 34 + row * 42;

          if (!tilesDrawn) {
            tft.fillRoundRect(x, y, 148, 38, 4, 0x18E3);
            tft.setTextColor(TFT_YELLOW, 0x18E3);
            tft.setTextSize(1);
            tft.setCursor(x + 6, y + 4);
            tft.printf("%2d. %s", foundIndex + 1, exItems.at(i).label.data());
          }

          std::array<char, 24> valBuf{};
          if (exItems.at(i).isTextValue) {
            snprintf(valBuf.data(), valBuf.size(), "%s", exItems.at(i).textVal.data());
          } else {
            snprintf(valBuf.data(), valBuf.size(), "%.*f %s", exItems.at(i).decimals, exItems.at(i).value, exItems.at(i).unit.data());
          }

          if (!tilesDrawn || strcmp(valBuf.data(), lastExStr.at(i).data()) != 0) {
            tft.setTextColor(TFT_WHITE, 0x18E3);
            tft.setTextSize(2);
tft.setCursor(x + 6, y + 18);
tft.printf("%-11s", valBuf.data());
strncpy(lastExStr.at(i).data(), valBuf.data(), 23);
}
slot++;
}
foundIndex++;
}
}
if (slot > 0) tilesDrawn = true;
exUpdated = false;
}
// --- ANSICHT 3: POWERBOX P2BUS TELEMETRIE (125000 BAUD, 2 SEITEN À 8 KACHELN) ---
else if (currentMode == MODE_EXBUS ) {
static std::array<bool, MAX_EXBUS_ITEMS> exBusTileDrawn{};
static std::array<std::array<char, 24>, MAX_EXBUS_ITEMS> lastExBusStr{};
static uint8_t lastExBusPage = 255;
static int lastExBusActive = -1;
static uint32_t lastExBusResetCheck = 0xFFFFFFFF;
int activeCount = 0;
for (int i = 1; i < MAX_EXBUS_ITEMS; i++) {
if (exBusItems.at(i).active) activeCount++;
}
if (lastExBusPage != exBusPage  || activeCount != lastExBusActive || exBusFrameCount < lastExBusResetCheck) {
tft.fillRect(8, 32, 304, 170, TFT_BLACK);
exBusTileDrawn.fill(false);
for (auto &s : lastExBusStr) s.fill('\0');
lastExBusPage = exBusPage;
lastExBusActive = activeCount;
}
lastExBusResetCheck = exBusFrameCount;
if (activeCount == 0) {
tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
tft.setTextSize(1);
tft.setCursor(14, 52);
tft.print("PowerBox P2BUS (125k) an Pin 22 anschliessen");
tft.setCursor(14, 72);
tft.setTextColor(TFT_CYAN, TFT_BLACK);
tft.printf("Empfangene Frames: %-10lu", exBusFrameCount );
return;
}
tft.setTextColor(TFT_GREEN, TFT_BLACK);
tft.setTextSize(1);
tft.setCursor(132, 216);
tft.printf("K:%2d | F:%lu", activeCount, exBusFrameCount );
int startIdx = exBusPage * 8;
int slot = 0;
int foundIndex = 0;
for (int i = 1; i < exBusItems.size(); i++) {
if (exBusItems.at(i).active) {
if (foundIndex >= startIdx && slot < 8) {
int col = slot % 2;
int row = slot / 2;
int x = 8 + col * 154;
int y = 34 + row * 42;
if (!exBusTileDrawn.at(i)) {
tft.fillRoundRect(x, y, 148, 38, 4, 0x3800);
tft.drawRoundRect(x, y, 148, 38, 4, TFT_ORANGE);
tft.setTextColor(TFT_YELLOW, 0x3800);
tft.setTextSize(1);
tft.setCursor(x + 6, y + 4);
tft.printf("%2d. %s", foundIndex + 1, exBusItems.at(i).label.data());
exBusTileDrawn.at(i) = true;
lastExBusStr.at(i).fill('\0');
}
std::array<char, 24> valBuf{};
snprintf(valBuf.data(), valBuf.size(), "%.*f %s", exBusItems.at(i).decimals, exBusItems.at(i).value, exBusItems.at(i).unit.data());
if (strcmp(valBuf.data(), lastExBusStr.at(i).data()) != 0) {
tft.setTextColor(TFT_WHITE, 0x3800);
tft.setTextSize(2);
tft.setCursor(x + 6, y + 18);
tft.printf("%-11s", valBuf.data());
strncpy(lastExBusStr.at(i).data(), valBuf.data(), 23);
}
slot++;
}
foundIndex++;
}
}
}
// --- ANSICHT 4: SERIAL MONITOR PASSTHROUGH, NMEA GPS & SBUS ---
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
uint16_t raw = constrain(sbusChannels.at(ch), 172, 1811);
if (lastSbusDrawn.at(ch) != raw || lastMonCount == 0xFFFFFFFF) {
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
lastSbusDrawn.at(ch) = raw;
}
}
lastMonCount = monByteCount;
return;
}
if (monBaudIdx == 0 && monGpsView) {
if (lastMonCount == monByteCount) return;
lastMonCount = monByteCount;
tft.setTextSize(1);
tft.setCursor(10, 74);
tft.setTextColor(TFT_GREEN, TFT_BLACK);
tft.printf("Sats: %-3s | NMEA: %-6lu ", gpsSats.data(), gpsSentenceCount);
if (gpsHasFix) {
tft.setTextColor(TFT_BLACK, TFT_GREEN);
tft.print(" 3D FIX OK ");
} else {
tft.setTextColor(TFT_WHITE, TFT_RED);
tft.print(" KEIN FIX  ");
}
tft.setTextColor(TFT_WHITE, 0x18E3);
tft.setTextSize(2);
tft.setCursor(14, 112);  tft.printf("%-11s", gpsLat.data());
tft.setCursor(168, 112); tft.printf("%-11s", gpsLon.data());
tft.setCursor(14, 166);  tft.printf("%-11s", gpsAlt.data());
tft.setCursor(168, 166); tft.printf("%-11s", gpsSpd.data());
tft.setTextColor(TFT_CYAN, 0x18E3);
tft.setTextSize(1);
tft.setCursor(245, 151); tft.print(gpsTime.data());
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
std::array<char, 26> lineBuf{};
int offset = row * 24;
if (offset < monPreviewLen) {
strncpy(lineBuf.data(), monPreview.data() + offset, 24);
}
tft.setCursor(14, 98 + row * 19);
tft.printf("%-24s", lineBuf.data());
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
static std::array<bool, MAX_SPORT_ITEMS> sportTileDrawn{};
static std::array<std::array<char, 24>, MAX_SPORT_ITEMS> lastSportStr{};
static uint8_t lastDrawnPage = 255;
static uint32_t lastResetCheck = 0xFFFFFFFF;
static int lastActiveCount = -1;
int activeCount = 0;
for (int i = 0; i < MAX_SPORT_ITEMS; i++) {
if (sportItems.at(i).active) activeCount++;
}
if (lastDrawnPage != sportPage || sportFrameCount < lastResetCheck || activeCount != lastActiveCount) {
tft.fillRect(8, 34, 304, 168, TFT_BLACK);
sportTileDrawn.fill(false);
for (auto &s : lastSportStr) s.fill('\0');
lastDrawnPage = sportPage;
lastActiveCount = activeCount;
}
lastResetCheck = sportFrameCount;
if (activeCount == 0) {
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
if (sportItems.at(i).active) {
if (foundIndex >= startIdx && slot < 8) {
int col = slot % 2;
int row = slot / 2;
int x = 8 + col * 154;
int y = 35 + row * 41;
if (!sportTileDrawn.at(i)) {
tft.fillRoundRect(x, y, 148, 37, 4, 0x2104);
tft.drawRoundRect(x, y, 148, 37, 4, TFT_DARKGREY);
tft.setTextColor(TFT_ORANGE, 0x2104);
tft.setTextSize(1);
tft.setCursor(x + 6, y + 4);
tft.printf("%2d. %s", foundIndex + 1, sportItems.at(i).name.data());
sportTileDrawn.at(i) = true;
lastSportStr.at(i).fill('\0');
}
std::array<char, 24> valBuf{};
snprintf(valBuf.data(), valBuf.size(), "%.*f %s", sportItems.at(i).decimals, sportItems.at(i).value, sportItems.at(i).unit.data());
if (strcmp(valBuf.data(), lastSportStr.at(i).data()) != 0) {
tft.setTextColor(TFT_WHITE, 0x2104);
tft.setTextSize(2);
tft.setCursor(x + 6, y + 17);
tft.printf("%-11s", valBuf.data());
strncpy(lastSportStr.at(i).data(), valBuf.data(), 23);
}
slot++;
}
foundIndex++;
}
}
}
}
// =========================================================================
// TOUCH-EINGABEN AUSWERTEN (INKL. JETIBOX LONG-PRESS)
// =========================================================================
void handleTouch() {
static uint32_t lastTouch = 0;
if (!ts.touched()) return;
TS_Point p = ts.getPoint();
if (p.z < 350) return;
int x = map(p.x, 200, 3800, 0, 320);
int y = map(p.y, 240, 3800, 0, 240);
// 2. Modus 1: JetiBox Tasten (mit echtem Long-Press solange der Finger hält)
if (currentMode == MODE_JETIBOX && y > 180) {
uint8_t pressedKey = JETI_KEY_NONE;
if (x < 80)       pressedKey = JETI_KEY_LEFT;
else if (x < 160) pressedKey = JETI_KEY_DOWN;
else if (x < 240) pressedKey = JETI_KEY_UP;
else              pressedKey = JETI_KEY_RIGHT;
if (pendingKey == pressedKey && millis() < keyHoldUntil + 80) {
keyHoldUntil = millis() + 150;
return;
}
if (millis() - lastTouch >= 220) {
lastTouch = millis();
pendingKey = pressedKey;
keyHoldUntil = millis() + 150;
}
return;
}
if (millis() - lastTouch < 220) return;
lastTouch = millis();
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
bool prevSpecial = (prevMode == MODE_MONITOR || prevMode == MODE_SPORT || prevMode == MODE_EXBUS);
bool currSpecial = (currentMode == MODE_MONITOR || currentMode == MODE_SPORT || currentMode == MODE_EXBUS);
if (prevSpecial || currSpecial) {
applySerial2Mode();
}
fullRedraw = true;
return;
}
// 2b. Modus 2: Jeti EX Seiten-Umschalter (1/2 <-> 2/2)
if (currentMode == MODE_TELEMETRY && y > 200 && x < 130) {
exPage = (exPage + 1) % 2;
fullRedraw = true;
return;
}
// 3. Modus 3: Jeti EX Bus Seiten-Umschalter, Poll/Sniffer & Reset
if (currentMode == MODE_EXBUS && y > 200) {
  if (x < 96) {
    exBusPage = (exBusPage + 1) % 2;
  } else if (x <= 176) {
    exBusActivePoll = !exBusActivePoll;
    applySerial2Mode();
  } else if (x > 240) {
    for (auto &item : exBusItems) item.active = false;
    exBusFrameCount = 0;
    exBusPage = 0;
  }
  fullRedraw = true;
}

// 4. Modus 4: Serial Monitor, NMEA GPS & SBUS Buttons
if (currentMode == MODE_MONITOR) {
if (y >= 34 && y <= 68) {
    if (x < 196) {
      monBaudIdx = (monBaudIdx + 1) % 5;
      if (monBaudIdx == 0) monGpsView = true;
      if (monBaudIdx != 4) monExBusPoll = false;
      applySerial2Mode();
    } else {
      monPreviewLen = 0;
      monPreview.fill('\0');
      if (monBaudIdx == 0) {
        if (monGpsView) { monGpsView = false; monHexView = false; }
        else if (!monHexView) { monHexView = true; }
        else { monGpsView = true; }
      } else if (monBaudIdx == 4) {
        if (!monExBusPoll && monHexView) { monExBusPoll = true; }
        else if (monExBusPoll && monHexView) { monHexView = false; }
        else { monExBusPoll = false; monHexView = true; }
      } else {
        monHexView = !monHexView;
      }
    }
    fullRedraw = true;

} else if (y > 200) {
if (x <= 205) {
monPaused = !monPaused;
} else {
monByteCount = 0;
monPreviewLen = 0;
monPreview.fill('\0');
sbusFrameCount = 0;
sbusChannels.fill(0);
gpsSentenceCount = 0;
gpsHasFix = false;
strcpy(gpsLat.data(), "---");
strcpy(gpsLon.data(), "---");
strcpy(gpsAlt.data(), "---");
strcpy(gpsSpd.data(), "---");
strcpy(gpsSats.data(), "0");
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
gpio_reset_pin((gpio_num_t)SPORT_TX_PIN);
gpio_set_direction((gpio_num_t)SPORT_TX_PIN, GPIO_MODE_INPUT);
gpio_set_pull_mode((gpio_num_t)SPORT_TX_PIN, GPIO_FLOATING);
setupServoPwm();
setServoMicroseconds(1500);
Serial2.begin(JETI_BAUD, SERIAL_8O2, JETI_PIN, -1);
CLEAR_PERI_REG_MASK(UART_CONF0_REG(2), UART_ERR_WR_MASK);
gpio_set_pull_mode((gpio_num_t)JETI_PIN, GPIO_PULLUP_ONLY);
drawUI();
}
void loop() {
if (currentMode == MODE_MENU) {
} else if (currentMode == MODE_SPORT) {
processSPortSerial();
} else if (currentMode == MODE_EXBUS) {
processExBusSerial();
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
