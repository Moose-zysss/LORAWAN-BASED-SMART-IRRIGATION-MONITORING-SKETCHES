/**
 * @file    Heltec_V4_PumpNode.ino
 * @brief   UART -> LoRa node with 3-pump irrigation control (4-ch relay),
 *          for Heltec WiFi LoRa 32 V4
 * @version 3.2.0
 *
 * The Heltec's WiFi / ESP-NOW is NOT used. An external ESP8266 receives the
 * ESP-NOW packets from the ESP32-C3 soil sensors and its own DHT22 reading,
 * and forwards both to this node over a framed, CRC-protected UART link.
 * This node aggregates the latest moisture readings, drives up to 3 pumps
 * through a relay module, and forwards moisture + humidity + pump states over
 * LoRa to the Firestore gateway.
 *
 * IRRIGATION RULE (per pump, see PUMP_CFG below)
 *   Pump N is driven by moisture sensor N. When that sensor's moisture is
 *   below the pump's threshold for LOW_CONFIRM_READINGS consecutive
 *   readings, pump N runs for its configured duration, then must wait out
 *   its soak time before it can start again. A pump never starts from a
 *   missing / timed-out sensor reading.
 *
 * OFFLINE HISTORY (v2.5)
 *   The pump node has no clock and never asks for one. The gateway acknowledges
 *   pump uplinks over LoRa; if no downlink is heard for GW_OFFLINE_MS the node
 *   keeps 10-minute averages (moisture / humidity / temperature / pump-on) in a
 *   RAM ring, stamped only with a record id and the node's own millis(). When the
 *   gateway is back it asks for the records one by one; each record is sent with
 *   its AGE in seconds, and the gateway (which owns the real time and knows the
 *   newest history record already in Firebase) converts age -> window start,
 *   validates it and queues it. Records are erased only after the gateway has
 *   acknowledged them.
 *
 * WIRING (unchanged)
 *   Relay IN1 -> GPIO4 (pump 1)   Relay IN2 -> GPIO5 (pump 2)
 *   Relay IN3 -> GPIO6 (pump 3)   Relay IN4 -> not connected (spare)
 *   ESP8266 TX -> GPIO39 (UART RX); ESP8266 RX <- GPIO40 (UART TX); GND common
 *
 * FQBN:   Heltec-esp32:esp32:heltec_wifi_lora_32_V4
 * Libs:   RadioLib 7.x, U8g2
 */

#include <Arduino.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <Preferences.h>

// =========================================================================
//  CONFIGURATION
// =========================================================================
#define FW_VERSION          "2.5"
#define SERIAL_BAUD         115200

// LoRa parameters (must match receiver node)
// Philippines (NTC MC 03-05-2007 as amended): non-specific SRD band 868.000-868.600 MHz,
// 25 mW erp. A 125 kHz signal centred on 868.0 would spill below the band edge, so the
// carrier sits at 868.3 (occupies 868.2375-868.3625 MHz).
#define LORA_FREQ_MHZ       868.3
#define LORA_BW_KHZ         125.0
#define LORA_SF             12
#define LORA_CR             8
#define LORA_SYNC_WORD      0x12
// SX1262 setting. The Heltec V4 front-end adds roughly +6 dB (28 dBm at the 22 dBm setting),
// so 22 radiates ~600 mW. 8 dBm keeps you near the 25 mW erp limit. Measure and adjust.
#define LORA_TX_POWER_DBM   8
#define LORA_PREAMBLE_LEN   8
#define LORA_TCXO_VOLTAGE   3.3

// Heltec WiFi LoRa 32 V4 pinout
#define LORA_NSS            8
#define LORA_SCK            9
#define LORA_MOSI           10
#define LORA_MISO           11
#define LORA_RST            12
#define LORA_BUSY           13
#define LORA_DIO1           14
#define FEM_EN              2
#define FEM_PA              46

#define OLED_SDA            17
#define OLED_SCL            18
#define OLED_RST            21
#define VEXT_PIN            36

// Application
#define SENSOR_COUNT        3

// ======================= SOIL SENSOR CALIBRATION ==========================
// HOW TO CALIBRATE (do it once per sensor):
//   1. Watch the Serial Monitor:  [DATA] S1 Raw=2412 Moisture=...
//   2. DRY : sensor in open air  -> note the typical Raw value
//   3. WET : sensor in water (up to the line) or in soaked, drained soil
//            -> note the typical Raw value
//   4. Type the two numbers into the table below for that sensor.
// Capacitive sensors: DRY gives the HIGHER number, WET the LOWER number.
// Every sensor is different, so each one has its own row.
struct Calib { uint16_t dry; uint16_t wet; };

//                           dry    wet
static const Calib CAL[SENSOR_COUNT + 1] = {
    {    0,    0 },   // index 0 is unused
    { 4095, 1500 },   // Sensor 1
    { 4095, 1200 },   // Sensor 2
    { 4095, 1200 },   // Sensor 3
};
// ==========================================================================
#define INVALID_MOISTURE    0xFF
#define INVALID_BATTERY     (-1)

#define LORA_SEND_INTERVAL  5000UL      // min gap between LoRa packets
#define LORA_HEARTBEAT_MS   30000UL     // send at least this often (humidity / pump state)
#define SENSOR_TIMEOUT_MS   30000UL
#define DISPLAY_UPDATE_MS   1000UL

// ---- PIN MAP: relay module + external ESP8266 UART ------------------------
#define PUMP_COUNT          3
#define RELAY1_PIN          4
#define RELAY2_PIN          5
#define RELAY3_PIN          6
#define DHT_UART_RX_PIN     39  // ESP8266 TX -> Heltec RX
#define DHT_UART_TX_PIN     40  // ESP8266 RX <- Heltec TX

// Most 4-ch relay boards are ACTIVE-LOW (IN pulled LOW = relay ON).
// Set to 0 if yours switches on a HIGH signal.
#define RELAY_ACTIVE_LOW    1
#if RELAY_ACTIVE_LOW
  #define RELAY_ON          LOW
  #define RELAY_OFF         HIGH
#else
  #define RELAY_ON          HIGH
  #define RELAY_OFF         LOW
#endif

// ---- ESP8266 UART bridge protocol ------------------------------------------
// Frame: [MAGIC][VER][TYPE][LEN][PAYLOAD x LEN][CRC8 over all preceding bytes]
// Must match ESP8266_DHT_UART.ino exactly.
#define DHT_UART_BAUD       9600
#define BR_MAGIC            0xD7
#define BR_VERSION          2
#define BR_TYPE_SENSOR      1
#define BR_TYPE_DHT         2
#define BR_HEADER_LEN       4
#define BR_MAX_PAYLOAD      16
#define BR_MAX_FRAME        (BR_HEADER_LEN + BR_MAX_PAYLOAD + 1)

#define DHT_TIMEOUT_MS      30000UL     // no good DHT frame for this long -> invalid
#define INVALID_HUMIDITY    0xFF
#define INVALID_TEMPERATURE (-128)   // int8_t sentinel = no DHT reading

// ---- Irrigation tuning -----------------------------------------------------
// Pump N is controlled by moisture sensor N.
#define LOW_CONFIRM_READINGS 2          // consecutive low readings before a pump may start

// ---- Offline history (kept while the gateway is unreachable) ----------------
#define GW_OFFLINE_MS       150000UL    // no downlink from gateway this long -> unavailable
#define HIST_WINDOW_MS      600000UL    // 10-minute averages (matches gateway HISTORY_WINDOW_S)
#define HIST_SAMPLE_MS      10000UL     // sampling period inside a window
#define HIST_RING_SLOTS     1008        // 7 days of windows, 12 bytes each in RAM
#define HIST_TX_DELAY_MS    300UL       // let the gateway switch TX -> RX
#define HIST_SYNC_HOLD_MS   15000UL     // no regular uplink while a backlog transfer is running
#define HIST_NONE_ID        0xFFFF
#define GW_CMD_MAGIC        0xA9        // gateway -> node: ack / send-next
#define HIST_MAGIC          0xB9        // node -> gateway: one history record
#define GW_CMD_ACK          0
#define GW_CMD_NEXT         1
#define PF_HIST_PENDING     0x80        // pump_flags bit7: node holds unsent history

// ---- Remote config (received from the gateway over LoRa) -------------------
#define CFG_MAGIC      0xC7
#define CFG_MIN_RUN_S  1
#define CFG_MAX_RUN_S  900              // safety cap, must match gateway CONFIG_MAX_DURATION_S

struct PumpConfig {
    uint8_t  pin;
    uint8_t  thresholdPct;   // start when moisture is BELOW this (%)
    uint32_t runMs;          // how long the pump stays on
    uint32_t soakMs;         // minimum wait after a run before it can restart
};

//                          pin         thresh  run time        soak time
static PumpConfig PUMP_CFG[PUMP_COUNT] = {
    { RELAY1_PIN,   40,     30UL * 1000UL,  10UL * 60UL * 1000UL },   // Pump 1
    { RELAY2_PIN,   40,     30UL * 1000UL,  10UL * 60UL * 1000UL },   // Pump 2
    { RELAY3_PIN,   40,     30UL * 1000UL,  10UL * 60UL * 1000UL },   // Pump 3
};

// =========================================================================
//  DATA STRUCTURES
// =========================================================================
// UART payload: soil sensor reading (7 bytes) — MUST match the ESP8266 sketch.
typedef struct __attribute__((packed)) {
    uint8_t  sensor_id;
    uint16_t raw_adc;
    int16_t  battery_mv;    // -1 = not measured
    uint16_t seq_num;
} BridgeSensor;
static_assert(sizeof(BridgeSensor) == 7, "BridgeSensor must be 7 bytes");

// UART payload: DHT22 reading (4 bytes) — MUST match the ESP8266 sketch.
typedef struct __attribute__((packed)) {
    int16_t humidityCentiPct;
    int16_t temperatureCentiC;
} BridgeDht;
static_assert(sizeof(BridgeDht) == 4, "BridgeDht must be 4 bytes");

// LoRa payload — MUST match the Firestore gateway. Packed = 11 bytes.
typedef struct __attribute__((packed)) {
    uint8_t  sensor1_moisture;
    uint8_t  sensor2_moisture;
    uint8_t  sensor3_moisture;
    uint16_t sensor1_seq;
    uint16_t sensor2_seq;
    uint16_t sensor3_seq;
    uint8_t  humidity;       // 0-100 %, INVALID_HUMIDITY (0xFF) = no reading
    uint8_t  pump_flags;     // bit0 = pump1_active, bit1 = pump2, bit2 = pump3
    int8_t   temperature;    // whole degrees C, INVALID_TEMPERATURE (-128) = no reading
} LoRaPayload;

static_assert(sizeof(LoRaPayload) == 12,
              "LoRaPayload must be 11 bytes; check gateway sketch.");

// Gateway -> pump node configuration (6 bytes) — MUST match the gateway.
typedef struct __attribute__((packed)) {
    uint8_t  magic;
    uint8_t  rev;
    uint8_t  thresholdPct;
    uint16_t durationS;
    uint8_t  crc;
} ConfigPacket;
static_assert(sizeof(ConfigPacket) == 6, "ConfigPacket must match gateway");

// Gateway -> pump node: "I am alive" + history handshake (5 bytes).
//   cmd NEXT : erase everything up to and including ackId, then send the oldest record.
//   cmd ACK  : erase everything up to and including ackId, nothing more wanted now.
//   ackId = HIST_NONE_ID : nothing to acknowledge.
typedef struct __attribute__((packed)) {
    uint8_t  magic;          // GW_CMD_MAGIC
    uint8_t  cmd;            // GW_CMD_ACK / GW_CMD_NEXT
    uint16_t ackId;
    uint8_t  crc;
} GwCmdPacket;
static_assert(sizeof(GwCmdPacket) == 5, "GwCmdPacket must match gateway");

// Pump node -> gateway: one 10-minute history record (14 bytes). No absolute time:
// the gateway derives the window from its own clock minus ageS.
typedef struct __attribute__((packed)) {
    uint8_t  magic;          // HIST_MAGIC
    uint16_t id;
    uint32_t ageS;           // seconds since the END of the window, at transmit time
    uint8_t  m;              // average moisture 0-100 %
    uint8_t  h;              // average humidity, 0xFF = none
    int8_t   t;              // average temperature, -128 = none
    uint8_t  pf;             // bit0-2: pump was on at any time in the window
    uint16_t remaining;      // records still stored after this one
    uint8_t  crc;
} HistPacket;
static_assert(sizeof(HistPacket) == 14, "HistPacket must match gateway");

// =========================================================================
//  GLOBALS
// =========================================================================
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);

// U8G2_R2 = display rotated 180 degrees (use U8G2_R0 for normal orientation)
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R2, OLED_RST, OLED_SCL, OLED_SDA);

struct SensorInfo {
    uint8_t  moisture;
    int16_t  battery_mv;
    uint16_t seq_num;
    uint32_t last_seen;
    bool     received;
    uint8_t  lowCount;      // consecutive readings below the pump threshold
};
SensorInfo sensors[SENSOR_COUNT + 1];

struct PumpState {
    bool     active;
    bool     everRan;
    uint32_t startedAt;
    uint32_t stoppedAt;
};
PumpState pumps[PUMP_COUNT];

HardwareSerial bridgeLink(1);
uint8_t  humidityPct       = INVALID_HUMIDITY;
int16_t  temperatureCentiC = 0;
int8_t   temperatureC      = INVALID_TEMPERATURE;   // sent over LoRa
uint32_t lastDhtGood       = 0;

uint8_t  bridgeBuf[BR_MAX_FRAME];
size_t   bridgeLen         = 0;
uint32_t bridgeSensorRx    = 0;   // good sensor frames
uint32_t bridgeDhtRx       = 0;   // good DHT frames
uint32_t bridgeBadFrames   = 0;   // CRC / length / range errors

unsigned long lastLoRaSend      = 0;
unsigned long lastDisplayUpdate = 0;
bool          loraSendPending   = false;

Preferences   prefs;
volatile bool rxFlag = false;
uint8_t       cfgRev = 0;                 // 0 = never configured

// ---- offline history state ----
struct HistRec { uint32_t endMs; uint16_t id; uint8_t m; uint8_t h; int8_t t; uint8_t pf; };
static HistRec  histRing[HIST_RING_SLOTS];
static uint16_t histHead = 0, histCount = 0;
static uint16_t histNextId = 0;
static uint32_t histDropped = 0;

struct HistAcc {
    uint32_t startMs;
    uint32_t mSum, mCnt, hSum, hCnt, tCnt;
    int32_t  tSum;
    uint8_t  pump;
    bool     sawOffline;     // gateway was unreachable at some point in this window
};
static HistAcc  histAcc = {};
static uint32_t histLastSample = 0;
static uint32_t lastGwRx = 0;           // last time ANY valid downlink was heard
static bool     gwOffline = false;
static uint32_t gwSyncUntil = 0;        // regular uplinks are held back until this time

// ---- non-blocking LoRa transmit ----
#define TXK_NONE 0
#define TXK_HIST 1
static bool     loraTxBusy = false;
static uint32_t loraTxStartedAt = 0, loraTxTimeoutMs = 0;
static uint8_t  txPendKind = TXK_NONE;  // downlink answer scheduled for txPendDue
static uint32_t txPendDue = 0;
void IRAM_ATTR onLoraDio1() { rxFlag = true; }

static void femTx() { digitalWrite(FEM_EN, HIGH); digitalWrite(FEM_PA, HIGH); }
// RX: front-end ENABLED (LNA in the receive path), PA/TX path off. With FEM_EN low the
// GC1109 is in shutdown and the node is nearly deaf - config downlinks never arrive.
static void femRx() { digitalWrite(FEM_EN, HIGH); digitalWrite(FEM_PA, LOW);  }

// Takes a raw pointer on purpose: the Arduino builder auto-generates prototypes for
// static functions and places them ABOVE the ConfigPacket typedef.
static uint8_t cfgChecksum(const uint8_t *b) {
    uint8_t x = 0xA5;
    for (size_t i = 0; i < 5; i++) x ^= b[i];   // all bytes before crc (6 - 1)
    return x;
}

// =========================================================================
//  PROTOTYPES
// =========================================================================
void setupPins();
void setupPumps();
void setupBridge();
void setupDisplay();
void setupLoRa();
void updateSensorData(uint8_t id, uint16_t raw, int16_t battery_mv, uint16_t seq);
void updateDisplay();
bool sendLoRaPacket();
bool loraTxStart(const uint8_t *data, size_t len);
void loraTxService();
void setPump(int idx, bool on);
void servicePumps();
void serviceBridge();
void processBridgeBuffer();
void handleBridgeFrame(uint8_t type, const uint8_t *payload, uint8_t len);
uint8_t crc8(const uint8_t *data, size_t len);
uint8_t pumpFlags();
uint8_t rawToMoisturePercent(uint8_t id, uint16_t raw);
void handleError(const char *msg);
void loadConfig();
void applyConfig(uint8_t rev, uint8_t thr, uint16_t durS, bool save);
void handleConfig(const ConfigPacket &c);
void serviceLoraRx();
void setupHistory();
void serviceHistory();
void noteGatewayAlive();
void handleGwCmd(const GwCmdPacket &c);

// =========================================================================
//  SETUP
// =========================================================================
void setup() {
    setupPumps();                 // first thing: relays must start OFF
    Serial.begin(SERIAL_BAUD);
    delay(1000);
    Serial.printf("\n[BOOT] Heltec V4 Pump Node v%s\n", FW_VERSION);
    for (int i = 1; i <= SENSOR_COUNT; i++) {
        Serial.printf("[CAL] S%d dry=%u wet=%u\n", i, CAL[i].dry, CAL[i].wet);
    }

    for (int i = 1; i <= SENSOR_COUNT; i++) {
        sensors[i].received   = false;
        sensors[i].moisture   = INVALID_MOISTURE;
        sensors[i].battery_mv = INVALID_BATTERY;
        sensors[i].seq_num    = 0;
        sensors[i].last_seen  = 0;
        sensors[i].lowCount   = 0;
    }

    setupPins();
    loadConfig();
    setupBridge();
    setupDisplay();
    setupLoRa();
    setupHistory();
    radio.startReceive();

    updateDisplay();
    Serial.println("[READY] Pump node initialized.");
}

// =========================================================================
//  LOOP
// =========================================================================
void loop() {
    unsigned long now = millis();

    // Sensor timeout
    for (int i = 1; i <= SENSOR_COUNT; i++) {
        if (sensors[i].received && (now - sensors[i].last_seen > SENSOR_TIMEOUT_MS)) {
            sensors[i].received = false;
            sensors[i].lowCount = 0;
            Serial.printf("[TIMEOUT] Sensor %d lost\n", i);
        }
    }

    // Read the UART first so pumps act on the newest data. LoRa transmit is
    // interrupt driven (startTransmit + DIO1), so nothing here ever waits on the radio.
    loraTxService();              // finish a running transmit / start a scheduled one
    serviceLoraRx();
    serviceBridge();
    servicePumps();
    serviceHistory();

    // Heartbeat so humidity / pump state reach the cloud even if no soil
    // sensor packet arrives.
    if (now - lastLoRaSend >= LORA_HEARTBEAT_MS) loraSendPending = true;

    // LoRa TX throttle
    // (held back while the gateway is pulling the history backlog, see handleGwCmd)
    if (loraSendPending && !loraTxBusy && txPendKind == TXK_NONE &&
        (now - lastLoRaSend >= LORA_SEND_INTERVAL) &&
        (int32_t)(gwSyncUntil - now) <= 0) {
        if (sendLoRaPacket()) {
            lastLoRaSend    = millis();
            loraSendPending = false;
        }
    }

    // OLED refresh
    if (now - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
        updateDisplay();
        lastDisplayUpdate = now;
    }

    delay(1);   // yield only; all radio work is interrupt driven
}

// =========================================================================
//  HARDWARE SETUP
// =========================================================================
void setupPins() {
    pinMode(VEXT_PIN, OUTPUT);
    digitalWrite(VEXT_PIN, LOW);   // enable OLED + antenna power
    delay(10);

    pinMode(FEM_EN, OUTPUT);
    pinMode(FEM_PA, OUTPUT);
    femRx();                       // RX by default; TX switches the FEM only while sending
}

void setupPumps() {
    for (int i = 0; i < PUMP_COUNT; i++) {
        pinMode(PUMP_CFG[i].pin, OUTPUT);
        digitalWrite(PUMP_CFG[i].pin, RELAY_OFF);
        pumps[i] = {};
    }
}

void setupBridge() {
    bridgeLink.setRxBufferSize(256);   // must be set before begin()
    bridgeLink.begin(DHT_UART_BAUD, SERIAL_8N1, DHT_UART_RX_PIN, DHT_UART_TX_PIN);
    lastDhtGood = millis();
    Serial.printf("[UART] Ready %lu baud RX=GPIO%d TX=GPIO%d\n",
                  (unsigned long)DHT_UART_BAUD, DHT_UART_RX_PIN, DHT_UART_TX_PIN);
}

void setupDisplay() {
    Wire.begin(OLED_SDA, OLED_SCL);
    display.begin();
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 10, "Pump Node Init...");
    display.sendBuffer();
    Serial.println("[OLED] Initialized");
}

void setupLoRa() {
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

    Serial.print("[LoRa] Init SX1262... ");
    int state = radio.begin(
        LORA_FREQ_MHZ,
        LORA_BW_KHZ,
        LORA_SF,
        LORA_CR,
        LORA_SYNC_WORD,
        LORA_TX_POWER_DBM,
        LORA_PREAMBLE_LEN,
        LORA_TCXO_VOLTAGE
    );

    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("FAILED (%d)\n", state);
        handleError("LoRa Init Failed");
        while (1) delay(1000);
    }

    radio.setDio2AsRfSwitch(true);
    radio.setCurrentLimit(140);
    radio.setCRC(true);
    radio.setDio1Action(onLoraDio1);

    Serial.println("OK");
    Serial.printf("[LoRa] %.1f MHz SF%d BW%.0f kHz TX %d dBm\n",
                  LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, LORA_TX_POWER_DBM);
}

// =========================================================================
//  ESP8266 UART BRIDGE RX (non-blocking, CRC-checked, self-resyncing)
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

static void dropBridgeBytes(size_t n) {
    if (n >= bridgeLen) { bridgeLen = 0; return; }
    memmove(bridgeBuf, bridgeBuf + n, bridgeLen - n);
    bridgeLen -= n;
}

// Parse as many complete frames as the buffer holds. On any error, drop one
// byte and rescan so a corrupted byte can never block the stream.
void processBridgeBuffer() {
    while (bridgeLen > 0) {
        if (bridgeBuf[0] != BR_MAGIC) { dropBridgeBytes(1); continue; }
        if (bridgeLen < BR_HEADER_LEN) return;                 // need more bytes

        const uint8_t ver  = bridgeBuf[1];
        const uint8_t type = bridgeBuf[2];
        const uint8_t plen = bridgeBuf[3];
        if (ver != BR_VERSION || plen > BR_MAX_PAYLOAD) {
            bridgeBadFrames++;
            dropBridgeBytes(1);
            continue;
        }

        const size_t total = BR_HEADER_LEN + plen + 1;
        if (bridgeLen < total) return;                         // need more bytes

        if (crc8(bridgeBuf, total - 1) != bridgeBuf[total - 1]) {
            bridgeBadFrames++;
            Serial.println("[UART] CRC error, resyncing");
            dropBridgeBytes(1);
            continue;
        }

        handleBridgeFrame(type, bridgeBuf + BR_HEADER_LEN, plen);
        dropBridgeBytes(total);
    }
}

void handleBridgeFrame(uint8_t type, const uint8_t *payload, uint8_t len) {
    if (type == BR_TYPE_SENSOR && len == sizeof(BridgeSensor)) {
        BridgeSensor s;
        memcpy(&s, payload, sizeof(s));
        if (s.sensor_id < 1 || s.sensor_id > SENSOR_COUNT) {
            bridgeBadFrames++;
            Serial.printf("[UART] Bad sensor_id %u\n", s.sensor_id);
            return;
        }
        bridgeSensorRx++;
        updateSensorData(s.sensor_id, s.raw_adc, s.battery_mv, s.seq_num);
        loraSendPending = true;

    } else if (type == BR_TYPE_DHT && len == sizeof(BridgeDht)) {
        BridgeDht d;
        memcpy(&d, payload, sizeof(d));
        if (d.humidityCentiPct < 0 || d.humidityCentiPct > 10000 ||
            d.temperatureCentiC < -4000 || d.temperatureCentiC > 8000) {
            bridgeBadFrames++;
            Serial.println("[UART-DHT] Out-of-range reading ignored");
            return;
        }
        bridgeDhtRx++;
        humidityPct       = (uint8_t)constrain((int)lroundf(d.humidityCentiPct / 100.0f), 0, 100);
        temperatureCentiC = d.temperatureCentiC;
        temperatureC      = (int8_t)constrain((int)lroundf(d.temperatureCentiC / 100.0f), -40, 80);
        lastDhtGood       = millis();
        Serial.printf("[UART-DHT] H=%.2f%% T=%.2fC\n",
                      d.humidityCentiPct / 100.0f, d.temperatureCentiC / 100.0f);
        loraSendPending = true;

    } else {
        bridgeBadFrames++;
        Serial.printf("[UART] Unknown frame type=%u len=%u\n", type, len);
    }
}

void serviceBridge() {
    while (bridgeLink.available() > 0) {
        if (bridgeLen >= sizeof(bridgeBuf)) bridgeLen = 0;     // safety, should not happen
        bridgeBuf[bridgeLen++] = (uint8_t)bridgeLink.read();
        processBridgeBuffer();
    }

    if (humidityPct != INVALID_HUMIDITY && millis() - lastDhtGood > DHT_TIMEOUT_MS) {
        humidityPct = INVALID_HUMIDITY;
        temperatureC = INVALID_TEMPERATURE;
        Serial.println("[UART-DHT] Timeout; humidity/temperature marked invalid");
        loraSendPending = true;
    }
}

void updateSensorData(uint8_t id, uint16_t raw, int16_t battery_mv, uint16_t seq) {
    sensors[id].moisture   = rawToMoisturePercent(id, raw);
    sensors[id].battery_mv = battery_mv;
    sensors[id].seq_num    = seq;
    sensors[id].last_seen  = millis();
    sensors[id].received   = true;

    if (sensors[id].moisture < PUMP_CFG[id - 1].thresholdPct) {
        if (sensors[id].lowCount < 255) sensors[id].lowCount++;
    } else {
        sensors[id].lowCount = 0;
    }

    if (battery_mv < 0) {
        Serial.printf("[DATA] S%u Raw=%4u Moisture=%3d%% Batt=-- Seq=%u\n",
                      id, raw, sensors[id].moisture, seq);
    } else {
        Serial.printf("[DATA] S%u Raw=%4u Moisture=%3d%% Batt=%4dmV Seq=%u\n",
                      id, raw, sensors[id].moisture, battery_mv, seq);
    }
}

// =========================================================================
//  LoRa TX
// =========================================================================
bool sendLoRaPacket() {
    LoRaPayload payload;

    payload.sensor1_moisture = sensors[1].received ? sensors[1].moisture : INVALID_MOISTURE;
    payload.sensor2_moisture = sensors[2].received ? sensors[2].moisture : INVALID_MOISTURE;
    payload.sensor3_moisture = sensors[3].received ? sensors[3].moisture : INVALID_MOISTURE;
    payload.sensor1_seq      = sensors[1].received ? sensors[1].seq_num  : 0;
    payload.sensor2_seq      = sensors[2].received ? sensors[2].seq_num  : 0;
    payload.sensor3_seq      = sensors[3].received ? sensors[3].seq_num  : 0;
    payload.humidity         = humidityPct;
    payload.pump_flags       = pumpFlags();
    payload.temperature      = temperatureC;

    const bool started = loraTxStart((const uint8_t *)&payload, sizeof(payload));

    if (started) {
        Serial.printf("[LoRa] TX | S1:%3d%% S2:%3d%% S3:%3d%% H:%3d%% T:%dC P:%d%d%d | UART sens=%lu dht=%lu bad=%lu\n",
                      payload.sensor1_moisture,
                      payload.sensor2_moisture,
                      payload.sensor3_moisture,
                      payload.humidity,
                      (int)payload.temperature,
                      pumps[0].active, pumps[1].active, pumps[2].active,
                      (unsigned long)bridgeSensorRx,
                      (unsigned long)bridgeDhtRx,
                      (unsigned long)bridgeBadFrames);
    } else {
        Serial.println("[LoRa] TX could not start - will retry");
    }
    return started;
}

// =========================================================================
//  PUMP CONTROL
// =========================================================================
void setPump(int idx, bool on) {
    PumpState &p = pumps[idx];
    uint32_t now = millis();

    digitalWrite(PUMP_CFG[idx].pin, on ? RELAY_ON : RELAY_OFF);
    p.active = on;
    if (on) {
        histAcc.pump |= (uint8_t)(1u << idx);   // never miss a short run between samples
        p.startedAt = now;
        Serial.printf("[PUMP%d] ON  (moisture %d%% < %d%%, run %lus)\n",
                      idx + 1, sensors[idx + 1].moisture,
                      PUMP_CFG[idx].thresholdPct,
                      (unsigned long)(PUMP_CFG[idx].runMs / 1000UL));
    } else {
        p.stoppedAt = now;
        p.everRan   = true;
        sensors[idx + 1].lowCount = 0;   // need fresh readings after the soak
        Serial.printf("[PUMP%d] OFF (soak %lus)\n", idx + 1,
                      (unsigned long)(PUMP_CFG[idx].soakMs / 1000UL));
    }
    loraSendPending = true;              // report the state change promptly
}

void servicePumps() {
    uint32_t now = millis();

    for (int i = 0; i < PUMP_COUNT; i++) {
        PumpState        &p  = pumps[i];
        const PumpConfig &c  = PUMP_CFG[i];
        const SensorInfo &si = sensors[i + 1];

        if (p.active) {
            // Run is time-bounded regardless of what the sensor does.
            if (now - p.startedAt >= c.runMs) setPump(i, false);
            continue;
        }

        bool soakDone = !p.everRan || (now - p.stoppedAt >= c.soakMs);
        bool sensorOk = si.received && si.moisture != INVALID_MOISTURE;

        if (soakDone && sensorOk &&
            si.moisture < c.thresholdPct &&
            si.lowCount >= LOW_CONFIRM_READINGS) {
            setPump(i, true);
        }
    }
}

uint8_t pumpFlags() {
    uint8_t f = 0;
    for (int i = 0; i < PUMP_COUNT; i++) {
        if (pumps[i].active) f |= (1 << i);
    }
    f |= (cfgRev & 0x0F) << 3;            // bits 3-6: applied config revision
    if (histCount > 0) f |= PF_HIST_PENDING;   // bit 7: unsent offline history
    return f;
}

// =========================================================================
//  OFFLINE HISTORY (RAM ring, no clock needed)
// =========================================================================
// Raw pointer on purpose (see cfgChecksum note about auto-generated prototypes).
static uint8_t linkChecksum(const uint8_t *b, size_t n) {
    uint8_t x = 0xA5;
    for (size_t i = 0; i < n; i++) x ^= b[i];
    return x;
}

void setupHistory() {
    const uint32_t now = millis();
    lastGwRx       = now;                       // assume reachable at boot; GW_OFFLINE_MS decides
    histLastSample = now;
    histAcc        = {};
    histAcc.startMs = now;
    histNextId     = (uint16_t)random(0x10000); // random start: stale acks can't match a new session
    Serial.printf("[HIST] ring=%u slots x %lus, offline after %lus without gateway downlink\n",
                  (unsigned)HIST_RING_SLOTS, (unsigned long)(HIST_WINDOW_MS / 1000UL),
                  (unsigned long)(GW_OFFLINE_MS / 1000UL));
}

void noteGatewayAlive() {
    lastGwRx = millis();
    if (gwOffline) {
        gwOffline = false;
        Serial.printf("[HIST] gateway reachable again, %u record(s) to hand over\n",
                      (unsigned)histCount);
    }
}

static void histPush(uint32_t endMs, uint8_t m, uint8_t h, int8_t t, uint8_t pf) {
    if (histCount >= HIST_RING_SLOTS) {          // full: overwrite the oldest
        histHead = (histHead + 1) % HIST_RING_SLOTS;
        histCount--;
        histDropped++;
    }
    uint16_t id = histNextId++;
    if (id == HIST_NONE_ID) id = histNextId++;
    HistRec &r = histRing[(histHead + histCount) % HIST_RING_SLOTS];
    r.endMs = endMs; r.id = id; r.m = m; r.h = h; r.t = t; r.pf = pf;
    histCount++;
    Serial.printf("[HIST] stored id=%u M=%u%% H=%u T=%d P=%u (pending=%u dropped=%lu)\n",
                  (unsigned)id, m, h, (int)t, pf, (unsigned)histCount, (unsigned long)histDropped);
}

// Drop every record up to and including the one with this id (gateway has it).
static void histAckThrough(uint16_t id) {
    for (uint16_t i = 0; i < histCount; i++) {
        if (histRing[(histHead + i) % HIST_RING_SLOTS].id == id) {
            const uint16_t n = i + 1;
            histHead  = (histHead + n) % HIST_RING_SLOTS;
            histCount = histCount - n;
            Serial.printf("[HIST] gateway confirmed up to id=%u, %u pending\n",
                          (unsigned)id, (unsigned)histCount);
            return;
        }
    }
}

static void histSample() {
    for (int i = 1; i <= SENSOR_COUNT; i++) {
        if (sensors[i].received && sensors[i].moisture <= 100) {
            histAcc.mSum += sensors[i].moisture;
            histAcc.mCnt++;
        }
    }
    if (humidityPct <= 100) { histAcc.hSum += humidityPct; histAcc.hCnt++; }
    if (temperatureC != INVALID_TEMPERATURE) { histAcc.tSum += temperatureC; histAcc.tCnt++; }
    for (int i = 0; i < PUMP_COUNT; i++) {
        if (pumps[i].active) histAcc.pump |= (uint8_t)(1u << i);
    }
}

static void histCloseWindow() {
    const uint32_t endMs = histAcc.startMs + HIST_WINDOW_MS;   // nominal end, no drift

    if (histAcc.sawOffline && histAcc.mCnt > 0) {
        const uint8_t m = (uint8_t)((histAcc.mSum + histAcc.mCnt / 2) / histAcc.mCnt);
        const uint8_t h = histAcc.hCnt
                        ? (uint8_t)((histAcc.hSum + histAcc.hCnt / 2) / histAcc.hCnt)
                        : (uint8_t)INVALID_HUMIDITY;
        int8_t t = INVALID_TEMPERATURE;
        if (histAcc.tCnt) {
            const int32_t c = (int32_t)histAcc.tCnt;
            t = (int8_t)((histAcc.tSum >= 0 ? histAcc.tSum + c / 2 : histAcc.tSum - c / 2) / c);
        }
        histPush(endMs, m, h, t, histAcc.pump & 0x07);
    }

    const bool carry = gwOffline;               // outage continues into the next window
    histAcc = {};
    histAcc.startMs   = endMs;
    histAcc.sawOffline = carry;
}

void serviceHistory() {
    const uint32_t now = millis();

    if (!gwOffline && (now - lastGwRx) >= GW_OFFLINE_MS) {
        gwOffline = true;
        Serial.println("[HIST] gateway unreachable - keeping 10-min history locally");
    }
    if (gwOffline) histAcc.sawOffline = true;

    if (now - histLastSample >= HIST_SAMPLE_MS) {
        histLastSample = now;
        histSample();
    }
    if (now - histAcc.startMs >= HIST_WINDOW_MS) histCloseWindow();
}

static void sendHistRecord() {
    if (histCount == 0) return;
    const HistRec r = histRing[histHead];       // oldest first

    HistPacket p;
    p.magic     = HIST_MAGIC;
    p.id        = r.id;
    p.ageS      = (millis() - r.endMs + 500UL) / 1000UL;   // computed at the real TX start
    p.m         = r.m;
    p.h         = r.h;
    p.t         = r.t;
    p.pf        = r.pf;
    p.remaining = (uint16_t)(histCount - 1);
    p.crc       = linkChecksum((const uint8_t *)&p, sizeof(p) - 1);

    const bool ok = loraTxStart((const uint8_t *)&p, sizeof(p));
    Serial.printf("[HIST] TX id=%u age=%lus remaining=%u -> %s\n",
                  (unsigned)r.id, (unsigned long)p.ageS, (unsigned)(histCount - 1),
                  ok ? "started" : "FAILED");
}

// ---- non-blocking transmit engine ----
bool loraTxStart(const uint8_t *data, size_t len) {
    if (loraTxBusy) return false;
    femTx();
    rxFlag = false;
    const int st = radio.startTransmit(data, len);
    if (st != RADIOLIB_ERR_NONE) {
        femRx();
        radio.startReceive();
        Serial.printf("[LoRa] startTransmit failed (%d)\n", st);
        return false;
    }
    loraTxBusy      = true;
    loraTxStartedAt = millis();
    loraTxTimeoutMs = (uint32_t)(radio.getTimeOnAir(len) / 1000ULL) + 1000UL;
    return true;
}

// Called every loop: completes a transmit on its DIO1 TX-done interrupt (with a
// safety timeout) and starts a scheduled downlink answer when it is due.
void loraTxService() {
    const uint32_t now = millis();

    if (loraTxBusy) {
        if (rxFlag || (now - loraTxStartedAt) > loraTxTimeoutMs) {
            const bool timedOut = !rxFlag;
            rxFlag = false;
            radio.finishTransmit();
            femRx();
            radio.startReceive();
            loraTxBusy = false;
            if (timedOut) Serial.println("[LoRa] TX done interrupt missing - recovered by timeout");
        }
        return;
    }

    if (txPendKind == TXK_HIST && !rxFlag && (int32_t)(now - txPendDue) >= 0) {
        txPendKind = TXK_NONE;
        sendHistRecord();
    }
}

void handleGwCmd(const GwCmdPacket &c) {
    if (c.magic != GW_CMD_MAGIC ||
        c.crc != linkChecksum((const uint8_t *)&c, sizeof(c) - 1) ||
        (c.cmd != GW_CMD_ACK && c.cmd != GW_CMD_NEXT)) {
        Serial.println("[HIST] invalid gateway command ignored");
        return;
    }
    noteGatewayAlive();

    const uint16_t ackId = c.ackId;
    if (ackId != HIST_NONE_ID) histAckThrough(ackId);

    if (c.cmd == GW_CMD_NEXT) {
        if (histCount > 0) {
            gwSyncUntil = millis() + HIST_SYNC_HOLD_MS;   // keep the channel free for the transfer
            txPendKind  = TXK_HIST;                       // answered by loraTxService() after
            txPendDue   = millis() + HIST_TX_DELAY_MS;    // the gateway has switched to RX
        } else {
            gwSyncUntil = 0;
            loraSendPending = true;                       // tell the gateway the backlog is empty
        }
    } else {
        gwSyncUntil = 0;
    }
}

// =========================================================================
//  OLED
// =========================================================================
void updateDisplay() {
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    display.drawStr(0, 9, "Irrigauge v" FW_VERSION);

    if (temperatureC != INVALID_TEMPERATURE) {
        char tBuf[12];
        snprintf(tBuf, sizeof(tBuf), "T:%dC", (int)temperatureC);
        display.drawStr(128 - 6 * strlen(tBuf), 9, tBuf);
    }

    display.drawHLine(0, 11, 128);

    int y = 21;
    for (int id = 1; id <= SENSOR_COUNT; id++) {
        char buf[32];

        snprintf(buf, sizeof(buf), "S%d:", id);
        display.drawStr(0, y, buf);

        if (sensors[id].received) {
            snprintf(buf, sizeof(buf), "%3d%%", sensors[id].moisture);
            display.drawStr(24, y, buf);

            if (sensors[id].battery_mv >= 0) snprintf(buf, sizeof(buf), "%4dmV", sensors[id].battery_mv);
            else                             snprintf(buf, sizeof(buf), "q:%u", sensors[id].seq_num);
            display.drawStr(64, y, buf);
        } else {
            display.drawStr(24, y, "--%");
            display.drawStr(64, y, "q:--");
        }

        if (pumps[id - 1].active) {
            // Countdown of the remaining run time (seconds), right-aligned.
            const uint32_t runMs   = PUMP_CFG[id - 1].runMs;
            const uint32_t elapsed = millis() - pumps[id - 1].startedAt;
            const uint32_t leftS   = (elapsed >= runMs) ? 0 : (runMs - elapsed + 999UL) / 1000UL;
            char cd[8];
            snprintf(cd, sizeof(cd), "%lus", (unsigned long)leftS);
            display.drawStr(128 - 6 * (int)strlen(cd), y, cd);
        }
        y += 10;
    }

    char statusBuf[32];
    snprintf(statusBuf, sizeof(statusBuf), "GW:%-4s Cfg:%u",
             gwOffline ? "LOST" : "OK", (unsigned)cfgRev);
    display.drawStr(0, y, statusBuf);
    y += 10;

    char queueBuf[32];
    snprintf(queueBuf, sizeof(queueBuf), "HQ:%u D:%lu RAM",
             (unsigned)histCount, (unsigned long)histDropped);
    display.drawStr(0, y, queueBuf);

    if (humidityPct != INVALID_HUMIDITY) {
        char hBuf[12];
        snprintf(hBuf, sizeof(hBuf), "H:%u%%", humidityPct);
        display.drawStr(92, y, hBuf);
    }

    display.sendBuffer();
}

// =========================================================================
//  REMOTE CONFIG (LoRa RX from gateway)
// =========================================================================
void loadConfig() {
    prefs.begin("pumpcfg", false);
    cfgRev = prefs.getUChar("rev", 0);
    if (cfgRev) {
        applyConfig(cfgRev, prefs.getUChar("thr", 40), prefs.getUShort("dur", 30), false);
    }
    Serial.printf("[CFG] rev=%u thr=%u%% run=%lus\n", cfgRev,
                  PUMP_CFG[0].thresholdPct, (unsigned long)(PUMP_CFG[0].runMs / 1000UL));
}

void applyConfig(uint8_t rev, uint8_t thr, uint16_t durS, bool save) {
    for (int i = 0; i < PUMP_COUNT; i++) {
        PUMP_CFG[i].thresholdPct = thr;
        PUMP_CFG[i].runMs = (uint32_t)durS * 1000UL;
    }
    for (int i = 1; i <= SENSOR_COUNT; i++) sensors[i].lowCount = 0;
    cfgRev = rev;
    if (save) {
        prefs.putUChar("rev", rev);
        prefs.putUChar("thr", thr);
        prefs.putUShort("dur", durS);
    }
}

void handleConfig(const ConfigPacket &c) {
    if (c.magic != CFG_MAGIC || c.crc != cfgChecksum((const uint8_t *)&c) || c.rev == 0 || c.rev > 15) {
        Serial.println("[CFG] invalid config packet ignored");
        return;
    }
    noteGatewayAlive();
    Serial.printf("[CFG] RX rev=%u thr=%u%% run=%us (stored rev=%u)\n",
                  c.rev, c.thresholdPct, c.durationS, cfgRev);
    uint8_t  thr  = min<uint8_t>(c.thresholdPct, 100);
    uint16_t durS = constrain((int)c.durationS, CFG_MIN_RUN_S, CFG_MAX_RUN_S);

    const bool same = (c.rev == cfgRev && thr == PUMP_CFG[0].thresholdPct &&
                       (uint32_t)durS * 1000UL == PUMP_CFG[0].runMs);
    if (!same) {
        applyConfig(c.rev, thr, durS, true);
        Serial.printf("[CFG] APPLIED rev=%u threshold=%u%% run=%us\n", c.rev, thr, durS);
    }
    loraSendPending = true;               // report the revision back (ack)
}

void serviceLoraRx() {
    if (loraTxBusy) return;               // DIO1 belongs to the running transmit
    if (!rxFlag) return;
    rxFlag = false;

    int len = radio.getPacketLength();
    if (len == (int)sizeof(ConfigPacket)) {
        ConfigPacket c;
        if (radio.readData((uint8_t *)&c, sizeof(c)) == RADIOLIB_ERR_NONE) handleConfig(c);
    } else if (len == (int)sizeof(GwCmdPacket)) {
        GwCmdPacket g;
        if (radio.readData((uint8_t *)&g, sizeof(g)) == RADIOLIB_ERR_NONE) handleGwCmd(g);
    } else {
        uint8_t junk[32];
        radio.readData(junk, min(len, (int)sizeof(junk)));
    }
    radio.startReceive();
}

// =========================================================================
//  UTILITIES
// =========================================================================
uint8_t rawToMoisturePercent(uint8_t id, uint16_t raw) {
    const Calib &c = CAL[id];
    if (c.dry == c.wet) return 0;                       // avoid divide-by-zero
    long percent = map((long)raw, (long)c.dry, (long)c.wet, 0, 100);
    return (uint8_t)constrain(percent, 0L, 100L);
}

void handleError(const char *msg) {
    Serial.printf("[ERROR] %s\n", msg);
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 20, "ERROR");
    display.drawStr(0, 34, msg);
    display.sendBuffer();
}
