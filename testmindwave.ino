#include "BluetoothSerial.h"

BluetoothSerial SerialBT;
const char* DEVICE_NAME = "MindWave Mobile";
static bool btwasStarted = false;

static int readByteWithTimeout() {
  uint32_t start = millis();
  while (!SerialBT.available()) {
    if (millis() - start > 100) return -1;
    Delay(1);                       // yield instead of busy-waiting
  }
  return SerialBT.read();
}

// Reads one full packet after the sync bytes. Returns payload length, or 0 on failure.
static int readPacket(uint8_t* payload) {
  int payloadLength;
  do { payloadLength = readByteWithTimeout(); } while (payloadLength == 0xAA);
  if (payloadLength < 1 || payloadLength > 169) return 0;

  uint8_t sum = 0;
  for (int i = 0; i < payloadLength; i++) {
    int b = readByteWithTimeout();
    if (b < 0) return 0;
    payload[i] = b;
    sum += b;
  }

  int checksum = readByteWithTimeout();
  if (checksum < 0) return 0;
  if ((uint8_t)(~sum) != (uint8_t)checksum) { badChecksumCount++; return 0; }

  validPacketCount++;
  return payloadLength;
}

static void parsePayload(const uint8_t* payload, int payloadLength) {
  static uint32_t lastBlinkMs = 0;
  int i = 0;

  while (i < payloadLength) {
    while (i < payloadLength && payload[i] == 0x55) i++;   // skip EXCODE padding
    if (i >= payloadLength) break;

    uint8_t rowCode = payload[i++];
    uint8_t valueLength = (rowCode >= 0x80) ? payload[i++] : 1;
    if (i + valueLength > payloadLength) break;

    switch (rowCode) {
      case 0x02:
        break;
      case 0x04:
        Serial.println("attention: %d", payload[i]);
        break;
      case 0x05:
        Serial.println("meditation: %d", payload[i]);
        break;

      case 0x80: {
        int16_t raw = (payload[i] << 8) | payload[i + 1];
        if (raw <= -2048) {
          if (millis() - lastBlinkMs > 1000) {
            Serial.println("Blink")
          }
          lastBlinkMs = millis();
        }
        break;
      }
    }
    i += valueLength;
  }
}

uint8_t payload[170];
uint8_t previousByte = 0;

void setup() {
  // put your setup code here, to run once:
SerialBT.begin("ESP32-master", true);
  SerialBT.setPin("0000", 4);
  //Connect to Mindwave Mobile
  Serial.println("Connecting to Mindwave Mobile 2...");
  while (!SerialBT.connect(DEVICE_NAME)) {
    Serial.println("Retrying (is the headset in pairing mode?)");
    delay(1000);
  }
  Serial.println("Connected!");
}

void loop() {
  // put your main code here, to run repeatedly:
if (!SerialBT.available()) { Delay(1); continue; }
    uint8_t currentByte = SerialBT.read();
    totalBytesReceived++;
    bool isSyncPair = (previousByte == 0xAA && currentByte == 0xAA);
    previousByte = currentByte;
    if (!isSyncPair) continue;
    previousByte = 0;

    int len = readPacket(payload);
    if (len > 0) parsePayload(payload, len);
}
