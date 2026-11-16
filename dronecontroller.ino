#include <WiFi.h>
#include <WiFiUdp.h>
#include "BluetoothSerial.h"
#include <Wire.h>

// Macros for working with the accelerometer
#define MPU_ADDR      0x68
#define PWR_MGMT_1    0x6B
#define PWR_MGMT_2    0x6C
#define ACCEL_CONFIG  0x1C
#define ACCEL_XOUT_H  0x3B

#define SPEED 20
#define TURN_SPEED 40
#define ATTENTION_THRESHOLD 60
#define MEDITATION_THRESHOLD 70
#define ENABLE_DRONE 1   // 0 = just print commands, 1 = really talk to the Tello
#define ENABLE_MIND 1  // 0 = just print commands, 1 = really receive from the Mindwave Mobile 2

#define BUTTON_PIN 4

#define EVT_BLINK   (1 << 0)
#define EVT_BUTTON  (1 << 1)



// ---------- Bluetooth (BCI) ----------
BluetoothSerial SerialBT;
const char* DEVICE_NAME = "MindWave Mobile";
static bool btwasStarted = false;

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

struct AccelerometerState {
  float x;
  float y;
};

static MindState mind = {0, 0, 200};
static AccelerometerState accelerometer = {0, 0};
static SemaphoreHandle_t mindMutex;
static SemaphoreHandle_t accelerometerMutex;
static SemaphoreHandle_t udpMutex;
static TaskHandle_t droneTaskHandle = NULL;
static volatile bool isFlying = false;
static TaskHandle_t bciTaskHandle = NULL;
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

static AccelerometerState getAccelerometer() {
  AccelerometerState copy;
  xSemaphoreTake(accelerometerMutex, portMAX_DELAY);
  copy = accelerometer;
  xSemaphoreGive(accelerometerMutex);
  return copy;
}
static void setAccelerometerField(bool x, int value)
{
  xSemaphoreTake(accelerometerMutex, portMAX_DELAY);
  if (x) accelerometer.x = value / 16384.0;
  else accelerometer.y = value / 16384.0;
  xSemaphoreGive(accelerometerMutex);
}

static int determineX(const AccelerometerState& a)
{
  if(a.x < -0.5)
    return 1;
  else if (a.x > 0.5)
    return -1;

  return 0;
}

static int determineY(const AccelerometerState& a)
{
  if (a.y > 0.5)
    return 1;
  else if (a.y < -0.5)
    return -1;

  return 0;
}

// -----------Accelerometer write command--------------------------
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// ---------- Drone commands (only called from droneTask) ----------
static void sendCommand(const char* cmd) {
#if ENABLE_DRONE
  xSemaphoreTake(udpMutex, portMAX_DELAY);
  udp.beginPacket(telloIP, telloPort);
  udp.print(cmd);
  udp.endPacket();
  xSemaphoreGive(udpMutex);
#endif
  // Serial.print("Sent: ");
  //Serial.println(cmd);
}

static void sendRC(int fb, int ud, int yaw) {
  char cmd[32];
  snprintf(cmd, sizeof(cmd), "rc 0 %d %d %d", fb, ud, yaw);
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
  sendCommand("battery?");
  for (;;) {
    uint32_t events = 0;
    xTaskNotifyWait(0, 0xFFFFFFFF, &events, pdMS_TO_TICKS(100));  // clear all bits on exit

    if (events & EVT_BLINK) {
      Serial.println("Blink");
      if (!isFlying) { sendCommand("takeoff"); isFlying = true; }
      else           { sendCommand("land");    isFlying = false; }
    }

    if (!isFlying) continue;

    MindState m = getMind();
    AccelerometerState a = getAccelerometer();
    if (m.signalQuality != 0) {
       sendCommand("rc 0 0 0 0");           // bad signal: hover
    } else {
      int fb = (determineMeditation(m) - determineAttention(m)) * SPEED;
      int ud = (determineY(a)) * TURN_SPEED;
      int yaw = (determineX(a)) * TURN_SPEED;
      sendRC(fb, ud, yaw);
    }
  }
}

// Task 3: periodic status report
void monitorTask(void* pvParameters) {
  for (;;) {
    MindState m = getMind();
    AccelerometerState a = getAccelerometer();
    Serial.printf("[bt=%d bytes=%lu ok=%lu bad=%lu | att=%d med=%d sig=%d flying=%d]\n",
                  SerialBT.connected(), (unsigned long)totalBytesReceived,
                  (unsigned long)validPacketCount, (unsigned long)badChecksumCount,
                  m.attention, m.meditation, m.signalQuality, isFlying);
    Serial.printf("Accelerometer: %f, %f\n", a.x, a.y);          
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
      Serial.print("Clicked");
      if (isFlying) { sendCommand("land"); vTaskDelay(pdMS_TO_TICKS(200)); }

      if (bciTaskHandle) vTaskSuspend(bciTaskHandle);   // stop reading from SerialBT first
      SerialBT.disconnect();
      vTaskDelay(pdMS_TO_TICKS(500));                   // give the link time to actually close
      SerialBT.end();
      vTaskDelay(pdMS_TO_TICKS(200));
      ESP.restart();
    }
    ulTaskNotifyTake(pdTRUE, 0);               // discard bounce edges that queued up
  }
}

// Task 5: Receive messages from the drone
static void rxTask(void* pvParameters) {
  char buf[128];

  for (;;) {
    int len = 0;

    xSemaphoreTake(udpMutex, portMAX_DELAY);
    if (udp.parsePacket() > 0) {
      len = udp.read(buf, sizeof(buf) - 1);
    }
    xSemaphoreGive(udpMutex);

    if (len > 0) {
      buf[len] = '\0';
      // strip trailing \r\n
      while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n')) buf[--len] = '\0';

      Serial.printf("Reply: %s\n", buf);
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Task 6: Accelerometer reading
static void accelerometerTask(void* pvParameters) {
  for (;;) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(ACCEL_XOUT_H);
    Wire.endTransmission(false);

    if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) == 6) {
      int16_t ax = Wire.read() << 8; ax |= Wire.read();
      int16_t ay = Wire.read() << 8; ay |= Wire.read();
      setAccelerometerField(true, ax);
      setAccelerometerField(false, ay);
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}


// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  mindMutex = xSemaphoreCreateMutex();
  udpMutex = xSemaphoreCreateMutex();
  accelerometerMutex = xSemaphoreCreateMutex();

  SerialBT.begin("ESP32-master", true);
  SerialBT.setPin("0000", 4);
#if ENABLE_MIND
  //Connect to Mindwave Mobile
  Serial.println("Connecting to Mindwave Mobile 2...");
  while (!SerialBT.connect(DEVICE_NAME)) {
    Serial.println("Retrying (is the headset in pairing mode?)");
    delay(1000);
  }
  Serial.println("Connected!");
#endif

//Connect to drone
#if ENABLE_DRONE
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid);
  Serial.print("Connecting to Tello drone...");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nConnected, IP: " + WiFi.localIP().toString());
  udp.begin(telloPort);
  sendCommand("command");
#endif

  //Setup accelerometer
  Wire.begin(21, 22); //22 SCL, 21 SDA
  Wire.setClock(400000);

  writeReg(PWR_MGMT_1, 0x80);    // reset
  delay(100);
  writeReg(PWR_MGMT_1, 0x01);    // wake, PLL clock
  writeReg(PWR_MGMT_2, 0x07);    // disable gyro axes (accel only)
  writeReg(ACCEL_CONFIG, 0x00);  // ±2g (0x08=±4g, 0x10=±8g, 0x18=±16g)

  // function, name, stack (bytes), param, priority, handle, core
  #if ENABLE_MIND
    xTaskCreatePinnedToCore(bciTask,     "bci",     4096, NULL, 3, &bciTaskHandle,             1);
  #endif
  xTaskCreatePinnedToCore(droneTask,   "drone",   4096, NULL, 2, &droneTaskHandle, 1);
  xTaskCreatePinnedToCore(monitorTask, "monitor", 3072, NULL, 1, NULL,             1);
  xTaskCreatePinnedToCore(buttonTask, "button", 4096, NULL, 2, &buttonTaskHandle, 1);
  #if ENABLE_DRONE
    xTaskCreatePinnedToCore(rxTask, "rx", 3072, NULL, 2, NULL, 1);
  #endif
  xTaskCreatePinnedToCore(accelerometerTask, "accelerometer", 4096, NULL, 2, NULL, 1);

  vTaskDelete(NULL);   // setup/loop task isn't needed anymore
}

void loop(){}