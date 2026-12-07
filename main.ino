#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <PubSubClient.h>

// Pins matching your Wokwi circuit
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int LED_PIN = 18;

// MPU6050 I2C address and registers
constexpr uint8_t MPU6050_ADDR = 0x68;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;

// Wokwi simulated WiFi and public MQTT broker settings
constexpr const char *WIFI_SSID = "Wokwi-GUEST";
constexpr const char *WIFI_PASSWORD = "";
constexpr const char *MQTT_BROKER = "broker.hivemq.com";
constexpr uint16_t MQTT_PORT = 1883;
constexpr const char *MQTT_TOPIC = "adwaithworks/esp32/task03/mpu6050";

// 50 ms timer tick -> Fast: 100 ms (2 ticks), Slow: 1000 ms (20 ticks)
constexpr uint32_t TIMER_TICK_MS = 50;
constexpr uint32_t FAST_TASK_TICKS = 2;
constexpr uint32_t SLOW_TASK_TICKS = 20;
constexpr float TILT_THRESHOLD_DEG = 25.0f;

// Non-blocking reconnect intervals
constexpr uint32_t WIFI_RETRY_MS = 3000;
constexpr uint32_t MQTT_RETRY_MS = 2000;

// Offline ring buffer for readings taken while disconnected
constexpr size_t BUFFER_CAPACITY = 50;

struct SensorReading {
  uint32_t timestampMs;
  float tiltDeg;
  bool alert;
};

SensorReading offlineBuffer[BUFFER_CAPACITY];
size_t bufHead = 0;
size_t bufTail = 0;
size_t bufCount = 0;

hw_timer_t *sampleTimer = nullptr;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool timerTickFlag = false;
volatile uint32_t isrTickCount = 0;

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

bool mpuReady = false;
uint32_t fastTicks = 0;
uint32_t slowTicks = 0;
uint32_t sensorReads = 0;
uint32_t publishedCount = 0;

uint32_t lastWifiAttemptMs = 0;
uint32_t lastMqttAttemptMs = 0;

float latestTiltDeg = 0.0f;
bool ledState = false;

void ARDUINO_ISR_ATTR onSampleTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  isrTickCount++;
  timerTickFlag = true;
  portEXIT_CRITICAL_ISR(&timerMux);
}

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool readAccelRaw(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  size_t requested = Wire.requestFrom(MPU6050_ADDR, static_cast<size_t>(6), true);
  if (requested != 6) {
    return false;
  }

  ax = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  ay = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  az = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  return true;
}

void pushReadingToBuffer(float tiltDeg, bool alert, uint32_t tsMs) {
  if (bufCount == BUFFER_CAPACITY) {
    // Drop oldest reading to keep the newest buffered data
    bufTail = (bufTail + 1) % BUFFER_CAPACITY;
    bufCount--;
  }
  offlineBuffer[bufHead] = {tsMs, tiltDeg, alert};
  bufHead = (bufHead + 1) % BUFFER_CAPACITY;
  bufCount++;
}

bool publishSingleReading(const SensorReading &item, bool buffered) {
  char payload[160];
  snprintf(
      payload,
      sizeof(payload),
      "{\"ts_ms\":%lu,\"tilt_deg\":%.1f,\"led\":\"%s\",\"buffered\":%s}",
      static_cast<unsigned long>(item.timestampMs),
      item.tiltDeg,
      item.alert ? "ON" : "OFF",
      buffered ? "true" : "false"
  );

  if (!mqttClient.publish(MQTT_TOPIC, payload)) {
    return false;
  }
  publishedCount++;
  return true;
}

void flushBufferedReadings(uint32_t nowMs) {
  while (bufCount > 0 && mqttClient.connected()) {
    SensorReading oldest = offlineBuffer[bufTail];
    if (!publishSingleReading(oldest, true)) {
      break;
    }
    bufTail = (bufTail + 1) % BUFFER_CAPACITY;
    bufCount--;
    mqttClient.loop();
    (void)nowMs;
  }
}

void serviceNetworkNonBlocking(uint32_t nowMs) {
  if (WiFi.status() != WL_CONNECTED) {
    if (nowMs - lastWifiAttemptMs >= WIFI_RETRY_MS) {
      lastWifiAttemptMs = nowMs;
      if (WiFi.status() == WL_IDLE_STATUS || WiFi.status() == WL_DISCONNECTED) {
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      }
    }
    return;
  }

  if (!mqttClient.connected()) {
    if (nowMs - lastMqttAttemptMs >= MQTT_RETRY_MS) {
      lastMqttAttemptMs = nowMs;
      String clientId = "esp32-task03-" + String(static_cast<uint32_t>(nowMs));
      if (mqttClient.connect(clientId.c_str())) {
        flushBufferedReadings(nowMs);
      }
    }
    return;
  }

  mqttClient.loop();
  if (bufCount > 0) {
    flushBufferedReadings(nowMs);
  }
}

void runFastSensorAndLedTask(uint32_t nowMs) {
  if (!mpuReady) {
    ledState = false;
    digitalWrite(LED_PIN, LOW);
    return;
  }

  int16_t rawAx = 0, rawAy = 0, rawAz = 0;
  if (!readAccelRaw(rawAx, rawAy, rawAz)) {
    return;
  }

  constexpr float ACCEL_SCALE_G = 16384.0f;
  float axG = rawAx / ACCEL_SCALE_G;
  float ayG = rawAy / ACCEL_SCALE_G;
  float azG = rawAz / ACCEL_SCALE_G;

  latestTiltDeg = atan2(axG, sqrt(ayG * ayG + azG * azG)) * 180.0f / PI;
  ledState = (fabs(latestTiltDeg) >= TILT_THRESHOLD_DEG);
  digitalWrite(LED_PIN, ledState ? HIGH : LOW);
  sensorReads++;

  SensorReading reading{nowMs, latestTiltDeg, ledState};
  if (WiFi.status() == WL_CONNECTED && mqttClient.connected()) {
    if (!publishSingleReading(reading, false)) {
      pushReadingToBuffer(latestTiltDeg, ledState, nowMs);
    }
  } else {
    pushReadingToBuffer(latestTiltDeg, ledState, nowMs);
  }
}

void runSlowSerialLogTask(uint32_t totalTicks) {
  bool netReady = (WiFi.status() == WL_CONNECTED && mqttClient.connected());
  Serial.print("Ticks: ");
  Serial.print(totalTicks);
  Serial.print(" | Reads: ");
  Serial.print(sensorReads);
  Serial.print(" | Tilt: ");
  Serial.print(latestTiltDeg, 1);
  Serial.print(" deg | LED: ");
  Serial.print(ledState ? "ON" : "OFF");
  Serial.print(" | Net: ");
  Serial.print(netReady ? "ONLINE" : "OFFLINE");
  Serial.print(" | Buf: ");
  Serial.print(bufCount);
  Serial.print(" | Sent: ");
  Serial.println(publishedCount);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  writeRegister(REG_PWR_MGMT_1, 0x00);

  Wire.beginTransmission(MPU6050_ADDR);
  mpuReady = (Wire.endTransmission() == 0);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiAttemptMs = millis();

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  sampleTimer = timerBegin(1000000);
  timerAttachInterrupt(sampleTimer, &onSampleTimer);
  timerAlarm(sampleTimer, TIMER_TICK_MS * 1000ULL, true, 0);
#else
  sampleTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(sampleTimer, &onSampleTimer, true);
  timerAlarmWrite(sampleTimer, TIMER_TICK_MS * 1000ULL, true);
  timerAlarmEnable(sampleTimer);
#endif
}

void loop() {
  uint32_t nowMs = millis();
  serviceNetworkNonBlocking(nowMs);

  bool shouldProcess = false;
  uint32_t totalTicksSnapshot = 0;

  portENTER_CRITICAL(&timerMux);
  if (timerTickFlag) {
    timerTickFlag = false;
    shouldProcess = true;
    totalTicksSnapshot = isrTickCount;
  }
  portEXIT_CRITICAL(&timerMux);

  if (!shouldProcess) {
    return;
  }

  fastTicks++;
  slowTicks++;

  if (fastTicks >= FAST_TASK_TICKS) {
    fastTicks = 0;
    runFastSensorAndLedTask(nowMs);
  }

  if (slowTicks >= SLOW_TASK_TICKS) {
    slowTicks = 0;
    runSlowSerialLogTask(totalTicksSnapshot);
  }
}
