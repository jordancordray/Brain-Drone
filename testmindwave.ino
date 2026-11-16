#include "BluetoothSerial.h"

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

BluetoothSerial SerialBT;
const char* DEVICE_NAME = "MindWave Mobile";

// Stats counters
static uint32_t badChecksumCount = 0;
static uint32_t validPacketCount = 0;
static uint32_t totalBytesReceived = 0;

// Reads one byte from the stream and counts it. Returns -1 if nothing arrives.
static int readByteCounted() {
  int b = SerialBT.read();
  if (b >= 0) totalBytesReceived++;
  return b;
}

static int readByteWithTimeout() {
  uint32_t start = millis();
  while (!SerialBT.available()) {
    if (millis() - start > 100) return -1;
    delay(1);  // yield instead of busy-waiting
  }
  return readByteCounted();
}

// Prints a status line once per second and blinks the LED while data flows.
static void reportStatus() {
  static uint32_t lastReportMs = 0;
  static uint32_t lastBytes = 0;

  uint32_t now = millis();
  if (now - lastReportMs < 1000) return;
  lastReportMs = now;

  uint32_t delta = totalBytesReceived - lastBytes;
  lastBytes = totalBytesReceived;

  if (delta == 0) {
    Serial.printf("[status] NO DATA in last second (connected: %s)\n",
                  SerialBT.connected() ? "yes" : "no");
    digitalWrite(LED_BUILTIN, LOW);
  } else {
    Serial.printf("[status] +%lu B/s | total: %lu B | valid pkts: %lu | bad checksums: %lu\n",
                  (unsigned long)delta,
                  (unsigned long)totalBytesReceived,
                  (unsigned long)validPacketCount,
                  (unsigned long)badChecksumCount);
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));  // toggle each second of activity
  }
}

// Reads one full packet after the sync bytes. Returns payload length, or 0 on failure.
static int readPacket(uint8_t* payload) {
  int payloadLength;
  do {
    payloadLength = readByteWithTimeout();
  } while (payloadLength == 0xAA);

  if (payloadLength < 1 || payloadLength > 169) return 0;

  uint8_t sum = 0;
  for (int i = 0; i < payloadLength; i++) {
    int b = readByteWithTimeout();
    if (b < 0) return 0;
    payload[i] = (uint8_t)b;
    sum += (uint8_t)b;
  }

  int checksum = readByteWithTimeout();
  if (checksum < 0) return 0;
  if ((uint8_t)(~sum) != (uint8_t)checksum) {
    badChecksumCount++;
    return 0;
  }

  validPacketCount++;
  return payloadLength;
}

static void parsePayload(const uint8_t* payload, int payloadLength) {
  static uint32_t lastBlinkMs = 0;
  int i = 0;

  while (i < payloadLength) {
    while (i < payloadLength && payload[i] == 0x55) i++;  // skip EXCODE padding
    if (i >= payloadLength) break;

    uint8_t rowCode = payload[i++];
    if (i >= payloadLength) break;
    uint8_t valueLength = (rowCode >= 0x80) ? payload[i++] : 1;
    if (i + valueLength > payloadLength) break;

    switch (rowCode) {
      case 0x02:  // poor signal quality
        break;
      case 0x04:
        Serial.printf("attention: %d\n", payload[i]);
        break;
      case 0x05:
        Serial.printf("meditation: %d\n", payload[i]);
        break;
      case 0x80: {
        if (valueLength >= 2) {
          int16_t raw = (int16_t)((payload[i] << 8) | payload[i + 1]);
          if (raw <= -2048) {
            if (millis() - lastBlinkMs > 1000) {
              Serial.println("Blink");
            }
            lastBlinkMs = millis();
          }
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
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

  SerialBT.begin("ESP32-master", true);  // true = master mode
  SerialBT.setPin("0000", 4);

  Serial.println("Connecting to MindWave Mobile...");
  while (!SerialBT.connect(DEVICE_NAME)) {
    Serial.println("Retrying (is the headset in pairing mode?)");
    delay(1000);
  }
  Serial.println("Connected!");
}

void loop() {
  reportStatus();

  if (!SerialBT.available()) {
    delay(1);
    return;
  }

  uint8_t currentByte = (uint8_t)readByteCounted();

  bool isSyncPair = (previousByte == 0xAA && currentByte == 0xAA);
  previousByte = currentByte;
  if (!isSyncPair) return;
  previousByte = 0;

  int len = readPacket(payload);
  if (len > 0) parsePayload(payload, len);
}
