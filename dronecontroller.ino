#include <WiFi.h>
#include <WiFiUdp.h>
#include "BluetoothSerial.h"

#define SPEED 10
#define ATTENTION_THRESHOLD 80
#define MEDITATION_THRESHOLD 80
#define ENABLE_DRONE 1   // 0 = just print commands (BCI testing), 1 = really talk to the Tello

#define BUTTON_PIN 2

#define EVT_BLINK   (1 << 0)
#define EVT_BUTTON  (1 << 1)



// ---------- Bluetooth (BCI) ----------
BluetoothSerial SerialBT;
const char* DEVICE_NAME = "MindWave Mobile";

// ---------- Wifi (drone) ----------
const char* ssid = "TELLO-C7127B";
const char* telloIP = "192.168.10.1";
const int telloPort = 8889;
WiFiUDP udp;

// ---------- Shared state ----------
struct MindState {
  int attention;
  int meditation;
  int signalQuality;   // 0 = good, 200 = no contact
};

static MindState mind = {0, 0, 200};
static SemaphoreHandle_t mindMutex;
static TaskHandle_t droneTaskHandle = NULL;
static volatile bool isFlying = false;

static TaskHandle_t buttonTaskHandle = NULL;

// Counters (written by bciTask, only read by monitorTask)
static volatile uint32_t totalBytesReceived = 0, validPacketCount = 0, badChecksumCount = 0;

// ---------- Shared-state helpers ----------
static MindState getMind() {
  MindState copy;
  xSemaphoreTake(mindMutex, portMAX_DELAY);
  copy = mind;
  xSemaphoreGive(mindMutex);
  return copy;
}

static void setMindField(uint8_t rowCode, int value) {
  xSemaphoreTake(mindMutex, portMAX_DELAY);
  if (rowCode == 0x02) mind.signalQuality = value;
  else if (rowCode == 0x04) mind.attention = value;
  else if (rowCode == 0x05) mind.meditation = value;
  xSemaphoreGive(mindMutex);
}

static bool determineAttention(const MindState& m) {
  return (m.attention >= ATTENTION_THRESHOLD && m.attention > m.meditation);
}

static bool determineMeditation(const MindState& m) {
  return (m.meditation >= MEDITATION_THRESHOLD && m.meditation > m.attention);
}

// ---------- Drone commands (only called from droneTask) ----------
static void sendCommand(const char* cmd) {
#if ENABLE_DRONE
  udp.beginPacket(telloIP, telloPort);
  udp.print(cmd);
  udp.endPacket();
#endif
  Serial.print("Sent: ");
  Serial.println(cmd);
}

static void sendRC(int fb) {
  char cmd[32];
  snprintf(cmd, sizeof(cmd), "rc 0 %d 0 0", fb);
  sendCommand(cmd);
}

// ---------- BCI parsing ----------
static int readByteWithTimeout() {
  uint32_t start = millis();
  while (!SerialBT.available()) {
    if (millis() - start > 100) return -1;
    vTaskDelay(1);                       // yield instead of busy-waiting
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
      case 0x04:
      case 0x05:
        setMindField(rowCode, payload[i]);
        break;

      case 0x80: {
        int16_t raw = (payload[i] << 8) | payload[i + 1];
        if (raw <= -2048) {
          if (millis() - lastBlinkMs > 1000 && droneTaskHandle) {
            xTaskNotify(droneTaskHandle, EVT_BLINK, eSetBits);// tell droneTask a blink happened
          }
          lastBlinkMs = millis();
        }
        break;
      }
    }
    i += valueLength;
  }
}

// ================= TASKS =================

// Task 1: pull bytes from the headset and parse them. Never blocks on anything slow.
void bciTask(void* pvParameters) {
  uint8_t payload[170];
  uint8_t previousByte = 0;

  for (;;) {
    if (!SerialBT.available()) { vTaskDelay(1); continue; }

    uint8_t currentByte = SerialBT.read();
    totalBytesReceived++;
    bool isSyncPair = (previousByte == 0xAA && currentByte == 0xAA);
    previousByte = currentByte;
    if (!isSyncPair) continue;
    previousByte = 0;

    int len = readPacket(payload);
    if (len > 0) parsePayload(payload, len);
  }
}

// Task 2: turn mind state into drone commands at a steady rate.
// The notification wait doubles as the 100 ms timer, so a blink wakes it immediately.
void droneTask(void* pvParameters) {
  for (;;) {
    uint32_t events = 0;
    xTaskNotifyWait(0, 0xFFFFFFFF, &events, pdMS_TO_TICKS(100));  // clear all bits on exit

    if (events & EVT_BUTTON) {
      // Example: button always lands (a safe "stop" button)
      sendCommand("land");
      isFlying = false;
    }

    if (events & EVT_BLINK) {
      if (!isFlying) { sendCommand("takeoff"); isFlying = true; }
      else           { sendCommand("land");    isFlying = false; }
    }

    if (!isFlying) continue;

    MindState m = getMind();
    if (m.signalQuality != 0) {
      sendCommand("rc 0 0 0 0");           // bad signal: hover
    } else {
      int fb = (determineAttention(m) - determineMeditation(m)) * SPEED;
      sendRC(fb);
    }
  }
}

// Task 3: periodic status report
void monitorTask(void* pvParameters) {
  for (;;) {
    MindState m = getMind();
    Serial.printf("[bt=%d bytes=%lu ok=%lu bad=%lu | att=%d med=%d sig=%d flying=%d]\n",
                  SerialBT.connected(), (unsigned long)totalBytesReceived,
                  (unsigned long)validPacketCount, (unsigned long)badChecksumCount,
                  m.attention, m.meditation, m.signalQuality, isFlying);
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

//Task 4: Button interrupt for safety landing
void IRAM_ATTR buttonISR() {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(buttonTaskHandle, &woken);
  portYIELD_FROM_ISR(woken);
}

void buttonTask(void* pvParameters) {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), buttonISR, FALLING);

  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   // sleep until the ISR fires
    vTaskDelay(pdMS_TO_TICKS(30));             // let the contacts settle

    if (digitalRead(BUTTON_PIN) == LOW) {      // still pressed = real press
      xTaskNotify(droneTaskHandle, EVT_BUTTON, eSetBits);

      while (digitalRead(BUTTON_PIN) == LOW)   // wait for release
        vTaskDelay(pdMS_TO_TICKS(10));
      vTaskDelay(pdMS_TO_TICKS(30));
    }
    ulTaskNotifyTake(pdTRUE, 0);               // discard bounce edges that queued up
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  mindMutex = xSemaphoreCreateMutex();

  SerialBT.begin("ESP32-master", true);
  SerialBT.setPin("0000", 4);

  Serial.println("Connecting to Mindwave Mobile 2...");
  while (!SerialBT.connect(DEVICE_NAME)) {
    Serial.println("Retrying (is the headset in pairing mode?)");
    delay(1000);
  }
  Serial.println("Connected!");

#if ENABLE_DRONE
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid);
  Serial.print("Connecting to Tello drone...");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nConnected, IP: " + WiFi.localIP().toString());
  udp.begin(telloPort);
  sendCommand("command");                  // enter SDK mode
#endif

  // function, name, stack (bytes), param, priority, handle, core
  xTaskCreatePinnedToCore(bciTask,     "bci",     4096, NULL, 3, NULL,             1);
  xTaskCreatePinnedToCore(droneTask,   "drone",   4096, NULL, 2, &droneTaskHandle, 1);
  xTaskCreatePinnedToCore(monitorTask, "monitor", 3072, NULL, 1, NULL,             1);
  xTaskCreatePinnedToCore(buttonTask, "button", 2048, NULL, 2, &buttonTaskHandle, 1);

  vTaskDelete(NULL);   // setup/loop task isn't needed anymore
}