#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

const char* DEVICE_NAME = "MindWave Mobile";
const char* ESP32_NAME = "ESP32-Master";

uint8_t payload[169];

uint32_t totalBytesReceived = 0;
uint32_t validPacketCount = 0;
uint32_t badChecksumCount = 0;

int readByteWithTimeout(uint32_t timeoutMs = 100) {
  uint32_t start = millis();

  while (!SerialBT.available()) {
    if (millis() - start >= timeoutMs) {
      return -1;
    }
    delay(1);
  }

  totalBytesReceived++;
  return SerialBT.read();
}

int readPacket(uint8_t* buffer) {
  int length = readByteWithTimeout();

  if (length < 1 || length > 169) {
    return 0;
  }

  uint8_t sum = 0;

  for (int i = 0; i < length; i++) {
    int value = readByteWithTimeout();

    if (value < 0) {
      return 0;
    }

    buffer[i] = (uint8_t)value;
    sum += buffer[i];
  }

  int checksum = readByteWithTimeout();

  if (checksum < 0 || (uint8_t)(~sum) != (uint8_t)checksum) {
    badChecksumCount++;
    return 0;
  }

  validPacketCount++;
  return length;
}

void parsePayload(const uint8_t* buffer, int length) {
  int i = 0;

  while (i < length) {
    // Skip EXCODE bytes.
    while (i < length && buffer[i] == 0x55) {
      i++;
    }

    if (i >= length) {
      break;
    }

    uint8_t code = buffer[i++];

    uint8_t valueLength = 1;

    if (code >= 0x80) {
      if (i >= length) {
        break;
      }

      valueLength = buffer[i++];
    }

    if (i + valueLength > length) {
      break;
    }

    switch (code) {
      case 0x02:  // Poor signal
        Serial.printf("Poor signal: %u\n", buffer[i]);
        break;

      case 0x04:  // Attention
        Serial.printf("Attention: %u\n", buffer[i]);
        break;

      case 0x05:  // Meditation
        Serial.printf("Meditation: %u\n", buffer[i]);
        break;

      case 0x16:  // Blink strength
        Serial.printf("Blink: %u\n", buffer[i]);
        break;

      case 0x80:  // Raw EEG wave value
        if (valueLength == 2) {
          int16_t rawValue =
              (int16_t)(((uint16_t)buffer[i] << 8) | buffer[i + 1]);

          Serial.printf("Raw EEG: %d\n", rawValue);
        }
        break;

      default:
        break;
    }

    i += valueLength;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("Starting Bluetooth...");

  // true enables master mode.
  if (!SerialBT.begin(ESP32_NAME, true)) {
    Serial.println("Bluetooth initialization failed.");
    while (true) {
      delay(1000);
    }
  }

  // MindWave Mobile headsets commonly use PIN 0000.
  SerialBT.setPin("0000", 4);

  Serial.printf("Connecting to %s...\n", DEVICE_NAME);

  while (!SerialBT.connect(DEVICE_NAME)) {
    Serial.println("Connection failed. Retrying...");
    delay(2000);
  }

  Serial.println("Connected to MindWave Mobile.");
}

void loop() {
  if (!SerialBT.available()) {
    delay(1);
    return;
  }

  int firstByte = readByteWithTimeout();

  if (firstByte != 0xAA) {
    return;
  }

  int secondByte = readByteWithTimeout();

  if (secondByte != 0xAA) {
    return;
  }

  int packetLength = readPacket(payload);

  if (packetLength > 0) {
    parsePayload(payload, packetLength);
  }
}