/*
 * ESP8266_DHT_UART.ino
 * External DHT22 node for Heltec WiFi LoRa 32 V4 pump controller.
 * DHT data is sent over a dedicated SoftwareSerial UART link.
 * USB Serial remains available for diagnostics.
 */
#include <Arduino.h>
#include <SoftwareSerial.h>
#include <DHT.h>

// UART wiring (cross TX/RX; connect grounds together):
// ESP8266 D7/GPIO13 TX -> Heltec UART RX (GPIO39 by default)
// ESP8266 D6/GPIO12 RX <- Heltec UART TX (GPIO40 by default)
// DHT22 DATA -> ESP8266 GPIO14 (NodeMCU D5), VCC -> 3V3, GND -> GND.
#define UART_BAUD                 9600
#define UART_RX_PIN               12  // ESP8266 GPIO12 / NodeMCU D6
#define UART_TX_PIN               13  // ESP8266 GPIO13 / NodeMCU D7
#define DHT_PIN                   14  // ESP8266 GPIO14 / NodeMCU D5
#define DHT_TYPE                  DHT22
#define DHT_READ_INTERVAL_MS      2500UL
#define DIAGNOSTICS_INTERVAL_MS   10000UL

#define DHT_PACKET_MAGIC          0xD7
#define DHT_PACKET_VERSION        1
#define DHT_FLAG_VALID            0x01
#define ACK_MAGIC                 0xA7
#define ACK_VERSION               1

// Fixed-width packet: must match PUMP_NODE_UART.ino exactly.
typedef struct __attribute__((packed)) {
  uint8_t  magic;
  uint8_t  version;
  uint16_t sequence;
  uint32_t senderUptimeMs;
  int16_t  humidityCentiPct;
  int16_t  temperatureCentiC;
  uint8_t  flags;
} DhtUartPacket;
static_assert(sizeof(DhtUartPacket) == 13, "DHT UART packet size mismatch");

typedef struct __attribute__((packed)) {
  uint8_t magic;
  uint8_t version;
  uint16_t sequence;
} DhtAckPacket;
static_assert(sizeof(DhtAckPacket) == 4, "DHT ACK packet size mismatch");

DHT dht(DHT_PIN, DHT_TYPE);
SoftwareSerial dhtLink(UART_RX_PIN, UART_TX_PIN); // constructor order: RX, TX

uint32_t lastReadAt = 0;
uint32_t lastDiagnosticsAt = 0;
uint32_t validReadCount = 0;
uint32_t invalidReadCount = 0;
uint32_t sendFailCount = 0;
uint32_t ackCount = 0;
uint16_t sequenceNumber = 0;
uint16_t lastAckSequence = 0;
uint8_t ackBuffer[sizeof(DhtAckPacket)] = {};
size_t ackBufferLength = 0;

static bool sendDhtPacket(float humidity, float temperature) {
  DhtUartPacket packet = {};
  packet.magic = DHT_PACKET_MAGIC;
  packet.version = DHT_PACKET_VERSION;
  packet.sequence = sequenceNumber++;
  packet.senderUptimeMs = millis();
  packet.flags = DHT_FLAG_VALID;
  packet.humidityCentiPct = (int16_t)lroundf(humidity * 100.0f);
  packet.temperatureCentiC = (int16_t)lroundf(temperature * 100.0f);

  size_t written = dhtLink.write((const uint8_t *)&packet, sizeof(packet));
  if (written != sizeof(packet)) {
    sendFailCount++;
    return false;
  }
  return true;
}

static void serviceIncomingAck() {
  while (dhtLink.available() > 0) {
    uint8_t b = (uint8_t)dhtLink.read();
    if (ackBufferLength == 0) {
      if (b != ACK_MAGIC) continue;
      ackBuffer[ackBufferLength++] = b;
      continue;
    }

    ackBuffer[ackBufferLength++] = b;
    if (ackBufferLength == sizeof(DhtAckPacket)) {
      DhtAckPacket ack;
      memcpy(&ack, ackBuffer, sizeof(ack));
      ackBufferLength = 0;
      if (ack.magic == ACK_MAGIC && ack.version == ACK_VERSION) {
        lastAckSequence = ack.sequence;
        ackCount++;
      }
    }
  }
}

static void serviceDht() {
  const uint32_t now = millis();
  if (now - lastReadAt < DHT_READ_INTERVAL_MS) return;
  lastReadAt = now;

  const float humidity = dht.readHumidity();
  const float temperature = dht.readTemperature();
  const bool valid = isfinite(humidity) && isfinite(temperature) &&
                     humidity >= 0.0f && humidity <= 100.0f &&
                     temperature >= -40.0f && temperature <= 80.0f;

  if (!valid) {
    invalidReadCount++;
    Serial.println(F("[DHT] Invalid reading; packet not sent"));
    return;
  }

  validReadCount++;
  const uint16_t sentSequence = sequenceNumber;
  const bool sent = sendDhtPacket(humidity, temperature);
  Serial.printf("[DHT] H=%.2f%% T=%.2fC seq=%u UART=%s\n",
                humidity, temperature, (unsigned)sentSequence,
                sent ? "sent" : "failed");
}

static void printDiagnostics() {
  const uint32_t now = millis();
  if (now - lastDiagnosticsAt < DIAGNOSTICS_INTERVAL_MS) return;
  lastDiagnosticsAt = now;
  Serial.printf("[STAT] valid=%lu invalid=%lu txFail=%lu ack=%lu lastAckSeq=%u freeHeap=%u\n",
                (unsigned long)validReadCount,
                (unsigned long)invalidReadCount,
                (unsigned long)sendFailCount,
                (unsigned long)ackCount,
                (unsigned)lastAckSequence,
                ESP.getFreeHeap());
}

void setup() {
  Serial.begin(115200); // USB/CH340 diagnostics only
  Serial.println();
  Serial.println(F("[BOOT] ESP8266 DHT UART node"));
  dhtLink.begin(UART_BAUD);
  dht.begin();
  lastReadAt = millis(); // first reading after one complete DHT interval
  Serial.printf("[UART] %lu baud RX=GPIO%u TX=GPIO%u; DHT=GPIO%u\n",
                (unsigned long)UART_BAUD, UART_RX_PIN, UART_TX_PIN, DHT_PIN);
}

void loop() {
  serviceIncomingAck();
  serviceDht();
  printDiagnostics();
  yield();
}
