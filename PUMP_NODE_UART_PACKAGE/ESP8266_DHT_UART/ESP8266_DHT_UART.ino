/*
 * ESP8266_DHT_UART.ino   (v2.0.0)
 *
 * ESP-NOW receiver + DHT22 reader for the Heltec WiFi LoRa 32 V4 pump node.
 *
 *   ESP32-C3 sensor nodes --(ESP-NOW)--> ESP8266 --(UART)--> Heltec pump node
 *
 * The Heltec's own WiFi/ESP-NOW is NOT used any more. This ESP8266 receives the
 * C3 SensorData packets and forwards them, plus its own DHT22 reading, to the
 * Heltec over a framed, CRC-protected UART link.
 *
 * IMPORTANT: on each ESP32-C3 sensor node set receiverMac[] to the MAC that
 * this sketch prints at boot ("ESP8266 MAC"). Channel must stay 1.
 *
 * WIRING (unchanged; cross TX/RX, common GND):
 *   ESP8266 D7/GPIO13 TX -> Heltec GPIO39 (UART RX)
 *   ESP8266 D6/GPIO12 RX <- Heltec GPIO40 (UART TX)   (not used by this sketch)
 *   DHT22 DATA -> ESP8266 GPIO14 (NodeMCU D5), VCC -> 3V3, GND -> GND
 *   ESP8266 GND <-> Heltec GND
 *
 * Libs: ESP8266 core, "DHT sensor library" (Adafruit) + "Adafruit Unified Sensor"
 */
#include <Arduino.h>
#include <SoftwareSerial.h>
#include <ESP8266WiFi.h>
#include <espnow.h>
#include <user_interface.h>
#include <DHT.h>

// =========================================================================
//  CONFIGURATION
// =========================================================================
#define FW_VERSION                "2.0.0"

#define UART_BAUD                 9600
#define UART_RX_PIN               12  // ESP8266 GPIO12 / NodeMCU D6
#define UART_TX_PIN               13  // ESP8266 GPIO13 / NodeMCU D7
#define DHT_PIN                   14  // ESP8266 GPIO14 / NodeMCU D5
#define DHT_TYPE                  DHT22
#define DHT_READ_INTERVAL_MS      20000UL
#define DIAGNOSTICS_INTERVAL_MS   10000UL

#define ESP_NOW_CHANNEL           1
#define SENSOR_COUNT              3
#define SENSOR_PACKET_SIZE        16
#define RX_QUEUE_SIZE             8     // buffers bursts from the 3 sensors

// ---- UART frame:  [MAGIC][VER][TYPE][LEN][PAYLOAD x LEN][CRC8 of all before] ----
// Must match PUMP_NODE_UART.ino exactly.
#define BR_MAGIC                  0xD7
#define BR_VERSION                2
#define BR_TYPE_SENSOR            1
#define BR_TYPE_DHT               2
#define BR_HEADER_LEN             4
#define BR_MAX_PAYLOAD            16
#define BR_MAX_FRAME              (BR_HEADER_LEN + BR_MAX_PAYLOAD + 1)

// =========================================================================
//  DATA STRUCTURES
// =========================================================================
// ESP-NOW packet from the ESP32-C3 — MUST match the sensor sketch (16 bytes).
typedef struct {
  int sensor_id;
  int raw_adc;
  int battery_mv;
  unsigned int seq_num;
} SensorData;
static_assert(sizeof(SensorData) == SENSOR_PACKET_SIZE, "SensorData must be 16 bytes");

// UART payloads (packed, little-endian on both chips)
typedef struct __attribute__((packed)) {
  uint8_t  sensor_id;
  uint16_t raw_adc;
  int16_t  battery_mv;   // -1 = not measured
  uint16_t seq_num;
} BridgeSensor;
static_assert(sizeof(BridgeSensor) == 7, "BridgeSensor must be 7 bytes");

typedef struct __attribute__((packed)) {
  int16_t humidityCentiPct;
  int16_t temperatureCentiC;
} BridgeDht;
static_assert(sizeof(BridgeDht) == 4, "BridgeDht must be 4 bytes");

// =========================================================================
//  GLOBALS
// =========================================================================
DHT dht(DHT_PIN, DHT_TYPE);
SoftwareSerial bridge(UART_RX_PIN, UART_TX_PIN);   // constructor order: RX, TX

// Single-producer (ESP-NOW callback) / single-consumer (loop) ring buffer.
SensorData rxQueue[RX_QUEUE_SIZE];
volatile uint8_t qHead = 0;
volatile uint8_t qTail = 0;

volatile uint32_t espNowRxCount   = 0;
volatile uint32_t espNowDropCount = 0;
uint32_t sensorFramesSent = 0;
uint32_t dhtFramesSent    = 0;
uint32_t uartFailCount    = 0;
uint32_t dhtValidCount    = 0;
uint32_t dhtInvalidCount  = 0;
uint32_t lastReadAt       = 0;
uint32_t lastDiagnosticsAt = 0;

// =========================================================================
//  UART FRAMING
// =========================================================================
uint8_t crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

bool sendFrame(uint8_t type, const uint8_t *payload, uint8_t len) {
  if (len > BR_MAX_PAYLOAD) return false;

  uint8_t frame[BR_MAX_FRAME];
  frame[0] = BR_MAGIC;
  frame[1] = BR_VERSION;
  frame[2] = type;
  frame[3] = len;
  memcpy(&frame[BR_HEADER_LEN], payload, len);
  const size_t body = BR_HEADER_LEN + len;
  frame[body] = crc8(frame, body);

  const size_t total = body + 1;
  if (bridge.write(frame, total) != total) {
    uartFailCount++;
    return false;
  }
  return true;
}

// =========================================================================
//  ESP-NOW RX (C3 sensors -> queue)
// =========================================================================
// Runs in SDK context: keep it short, no Serial, no UART.
void onEspNowRecv(uint8_t *mac, uint8_t *data, uint8_t len) {
  if (!data || len != sizeof(SensorData)) {
    espNowDropCount++;
    return;
  }

  SensorData packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.sensor_id < 1 || packet.sensor_id > SENSOR_COUNT) {
    espNowDropCount++;
    return;
  }

  const uint8_t next = (uint8_t)((qHead + 1) % RX_QUEUE_SIZE);
  if (next == qTail) {            // queue full -> drop newest
    espNowDropCount++;
    return;
  }
  rxQueue[qHead] = packet;
  qHead = next;
  espNowRxCount++;
}

void setupEspNow() {
  WiFi.persistent(false);         // never write WiFi settings to flash
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  wifi_set_channel(ESP_NOW_CHANNEL);

  if (esp_now_init() != 0) {
    Serial.println(F("[ESP-NOW] init FAILED, restarting..."));
    delay(2000);
    ESP.restart();
  }
  esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);   // receive only
  esp_now_register_recv_cb(onEspNowRecv);

  Serial.printf("[ESP-NOW] Ready, channel=%u\n", (unsigned)wifi_get_channel());
  Serial.printf("[INFO] ESP8266 MAC (put this in sensor receiverMac[]): %s\n",
                WiFi.macAddress().c_str());
}

// Forward every queued sensor packet to the Heltec.
void serviceSensorQueue() {
  while (qTail != qHead) {
    const SensorData packet = rxQueue[qTail];
    qTail = (uint8_t)((qTail + 1) % RX_QUEUE_SIZE);

    BridgeSensor out;
    out.sensor_id  = (uint8_t)packet.sensor_id;
    out.raw_adc    = (uint16_t)constrain(packet.raw_adc, 0, 65535);
    out.battery_mv = (int16_t)constrain(packet.battery_mv, -1, 32767);
    out.seq_num    = (uint16_t)(packet.seq_num & 0xFFFF);

    const bool ok = sendFrame(BR_TYPE_SENSOR, (const uint8_t *)&out, sizeof(out));
    if (ok) sensorFramesSent++;
    Serial.printf("[SENSOR] S%d raw=%d batt=%d seq=%u UART=%s\n",
                  packet.sensor_id, packet.raw_adc, packet.battery_mv,
                  (unsigned)(packet.seq_num & 0xFFFF), ok ? "sent" : "FAILED");
    yield();
  }
}

// =========================================================================
//  DHT22 -> UART
// =========================================================================
void serviceDht() {
  const uint32_t now = millis();
  if (now - lastReadAt < DHT_READ_INTERVAL_MS) return;
  lastReadAt = now;

  const float humidity    = dht.readHumidity();
  const float temperature = dht.readTemperature();
  const bool valid = isfinite(humidity) && isfinite(temperature) &&
                     humidity >= 0.0f && humidity <= 100.0f &&
                     temperature >= -40.0f && temperature <= 80.0f;

  if (!valid) {
    dhtInvalidCount++;
    Serial.println(F("[DHT] Invalid reading; frame not sent"));
    return;
  }
  dhtValidCount++;

  BridgeDht out;
  out.humidityCentiPct  = (int16_t)lroundf(humidity * 100.0f);
  out.temperatureCentiC = (int16_t)lroundf(temperature * 100.0f);

  const bool ok = sendFrame(BR_TYPE_DHT, (const uint8_t *)&out, sizeof(out));
  if (ok) dhtFramesSent++;
  Serial.printf("[DHT] H=%.2f%% T=%.2fC UART=%s\n",
                humidity, temperature, ok ? "sent" : "FAILED");
}

// =========================================================================
//  DIAGNOSTICS
// =========================================================================
void printDiagnostics() {
  const uint32_t now = millis();
  if (now - lastDiagnosticsAt < DIAGNOSTICS_INTERVAL_MS) return;
  lastDiagnosticsAt = now;

  Serial.printf("[STAT] ESP-NOW rx=%lu drop=%lu | UART sensor=%lu dht=%lu fail=%lu | "
                "DHT ok=%lu bad=%lu | heap=%u\n",
                (unsigned long)espNowRxCount,
                (unsigned long)espNowDropCount,
                (unsigned long)sensorFramesSent,
                (unsigned long)dhtFramesSent,
                (unsigned long)uartFailCount,
                (unsigned long)dhtValidCount,
                (unsigned long)dhtInvalidCount,
                ESP.getFreeHeap());
}

// =========================================================================
//  SETUP / LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);           // USB diagnostics only
  Serial.println();
  Serial.printf("[BOOT] ESP8266 ESP-NOW -> UART bridge v%s\n", FW_VERSION);

  bridge.begin(UART_BAUD);
  dht.begin();
  setupEspNow();

  lastReadAt = millis();          // first DHT read after one full interval
  Serial.printf("[UART] %lu baud TX=GPIO%u RX=GPIO%u | DHT=GPIO%u\n",
                (unsigned long)UART_BAUD, UART_TX_PIN, UART_RX_PIN, DHT_PIN);
}

void loop() {
  serviceSensorQueue();
  serviceDht();
  printDiagnostics();
  yield();
}
