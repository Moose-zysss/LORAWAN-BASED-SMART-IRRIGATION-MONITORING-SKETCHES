/**
 * @file    Heltec_V4_PumpNode.ino
 * @brief   ESP-NOW -> LoRa node with 3-pump irrigation control (4-ch relay)
 *          and remote DHT humidity via ESP8266 SoftAP/UDP, for Heltec WiFi LoRa 32 V4
 * @version 3.0.0
 *
 * Receives SensorData packets over ESP-NOW from ESP32-C3 sensor nodes,
 * aggregates the latest moisture readings, drives up to 3 pumps through a
 * relay module, reads a DHT humidity sensor, and forwards moisture +
 * humidity + pump states over LoRa to the Firestore gateway.
 *
 * IRRIGATION RULE (per pump, see PUMP_CFG below)
 *   Pump N is driven by moisture sensor N. When that sensor's moisture is
 *   below the pump's threshold for LOW_CONFIRM_READINGS consecutive
 *   readings, pump N runs for its configured duration, then must wait out
 *   its soak time before it can start again. A pump never starts from a
 *   missing / timed-out sensor reading.
 *
 * WIRING (change the pins in the PIN MAP below if yours differ)
 *   Relay IN1 -> GPIO4 (pump 1)   Relay IN2 -> GPIO5 (pump 2)
 *   Relay IN3 -> GPIO6 (pump 3)   Relay IN4 -> not connected (spare)
 *   DHT sensor -> ESP8266 NodeMCU D5 (GPIO14), not the Heltec.
 *
 * FQBN:   Heltec-esp32:esp32:heltec_wifi_lora_32_V4
 * Libs:   RadioLib 7.x, U8g2
 *
 * At boot the node prints its own MAC. Paste that MAC into the
 * sensor node's receiverMac[] array.
 */

#include <Arduino.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFiUdp.h>
#include <Preferences.h>

// =========================================================================
//  CONFIGURATION
// =========================================================================
#define FW_VERSION          "3.1.0"
#define SERIAL_BAUD         115200

// Wi-Fi/ESP-NOW shared radio channel. ESP8266 SoftAP and all ESP-NOW nodes
// must use this same 2.4 GHz channel.
#define ESP_NOW_CHANNEL     1

// ESP8266 DHT gateway network (must match ESP8266_DHT_GATEWAY.ino)
#define SENSOR_AP_SSID      "IRR-DHT-GATEWAY"
#define SENSOR_AP_PASSWORD  "ChangeThis8266!"   // 8+ characters; change on both sketches
#define SENSOR_AP_CHANNEL   ESP_NOW_CHANNEL
#define SENSOR_AP_IP        IPAddress(192, 168, 4, 1)
#define HELTEC_STATIC_IP    IPAddress(192, 168, 4, 2)
#define SENSOR_NETMASK      IPAddress(255, 255, 255, 0)
#define DHT_UDP_PORT        4210
#define DHT_LINK_TIMEOUT_MS 15000UL
#define WIFI_RETRY_MS       5000UL
#define WIFI_CONNECT_WAIT_MS 10000UL

// LoRa parameters (must match receiver node)
#define LORA_FREQ_MHZ       868.0
#define LORA_BW_KHZ         125.0
#define LORA_SF             12
#define LORA_CR             8
#define LORA_SYNC_WORD      0x12
#define LORA_TX_POWER_DBM   22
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
#define DRY_VALUE           2600
#define WET_VALUE           1800
#define INVALID_MOISTURE    0xFF
#define INVALID_BATTERY     (-1)

#define LORA_SEND_INTERVAL  5000UL      // min gap between LoRa packets
#define LORA_HEARTBEAT_MS   30000UL     // send at least this often (humidity / pump state)
#define SENSOR_TIMEOUT_MS   30000UL
#define DISPLAY_UPDATE_MS   1000UL

// ---- PIN MAP: relay module + DHT -------------------------------------------
#define PUMP_COUNT          3
#define RELAY1_PIN          4
#define RELAY2_PIN          5
#define RELAY3_PIN          6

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

// ---- Remote DHT gateway -----------------------------------------------------
#define INVALID_HUMIDITY    0xFF
#define DHT_PACKET_MAGIC    0xD7
#define DHT_PACKET_VERSION  1
#define DHT_FLAG_VALID      0x01

// ---- Irrigation tuning -----------------------------------------------------
// Pump N is controlled by moisture sensor N.
#define LOW_CONFIRM_READINGS 2          // consecutive low readings before a pump may start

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
// Wire format — MUST match the sensor node (ESP32-C3).
// Both are 32-bit targets, no packing -> 16 bytes.
typedef struct {
    int          sensor_id;
    int          raw_adc;
    int          battery_mv;    // -1 = not measured
    unsigned int seq_num;
} SensorData;

static_assert(sizeof(SensorData) == 16,
              "SensorData must be 16 bytes; check sensor sketch.");

// Versioned fixed-width UDP packet from ESP8266. Measurements are scaled by
// 100 to avoid floating-point layout/ABI differences between ESP8266 and ESP32.
typedef struct __attribute__((packed)) {
    uint8_t  magic;
    uint8_t  version;
    uint16_t sequence;
    uint32_t senderUptimeMs;
    int16_t  humidityCentiPct;  // 0..10000
    int16_t  temperatureCentiC; // -4000..8000
    uint8_t  flags;             // bit 0: both measurements valid
} DhtUdpPacket;
static_assert(sizeof(DhtUdpPacket) == 13, "DHT UDP packet size mismatch");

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
} LoRaPayload;

static_assert(sizeof(LoRaPayload) == 11,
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

// =========================================================================
//  GLOBALS
// =========================================================================
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, OLED_RST, OLED_SCL, OLED_SDA);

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

WiFiUDP dhtUdp;
uint8_t  humidityPct = INVALID_HUMIDITY;
int16_t  temperatureCentiC = INT16_MIN;
uint32_t lastDhtPacketAt = 0;
uint16_t lastDhtSequence = 0;
bool     haveDhtSequence = false;
bool     dhtLinkValid = false;
uint32_t dhtPacketsAccepted = 0;
uint32_t dhtPacketsRejected = 0;
uint32_t lastWiFiAttempt = 0;
uint32_t wifiAttemptStarted = 0;
bool     wifiConnectPending = false;

unsigned long lastLoRaSend      = 0;
unsigned long lastDisplayUpdate = 0;
bool          loraSendPending   = false;
uint32_t      espNowRxCount     = 0;
uint32_t      espNowRxDropped   = 0;

Preferences   prefs;
volatile bool rxFlag = false;
uint8_t       cfgRev = 0;                 // 0 = never configured
void IRAM_ATTR onLoraDio1() { rxFlag = true; }

static void femTx() { digitalWrite(FEM_EN, HIGH); digitalWrite(FEM_PA, HIGH); }
static void femRx() { digitalWrite(FEM_EN, LOW);  digitalWrite(FEM_PA, LOW);  }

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
void setupSensorGatewayWiFi();
void serviceSensorGatewayWiFi();
void serviceDhtUdp();
bool validateDhtPacket(const DhtUdpPacket &packet);
void serviceRemoteDhtTimeout();
void setupDisplay();
void setupLoRa();
void setupESPNow();
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len);
void updateSensorData(const SensorData *data);
void updateDisplay();
void sendLoRaPacket();
void setPump(int idx, bool on);
void servicePumps();
uint8_t pumpFlags();
uint8_t rawToMoisturePercent(uint16_t raw);
void handleError(const char *msg);
void loadConfig();
void applyConfig(uint8_t rev, uint8_t thr, uint16_t durS, bool save);
void handleConfig(const ConfigPacket &c);
void serviceLoraRx();

// =========================================================================
//  SETUP
// =========================================================================
void setup() {
    setupPumps();                 // first thing: relays must start OFF
    Serial.begin(SERIAL_BAUD);
    delay(1000);
    Serial.printf("\n[BOOT] Heltec V4 Pump Node v%s\n", FW_VERSION);

    setupPins();
    loadConfig();
    setupDisplay();
    setupLoRa();
    setupESPNow();
    setupSensorGatewayWiFi();
    radio.startReceive();

    for (int i = 1; i <= SENSOR_COUNT; i++) {
        sensors[i].received   = false;
        sensors[i].moisture   = INVALID_MOISTURE;
        sensors[i].battery_mv = INVALID_BATTERY;
        sensors[i].seq_num    = 0;
        sensors[i].last_seen  = 0;
        sensors[i].lowCount   = 0;
    }

    updateDisplay();
    Serial.println("[READY] Pump node initialized.");
    Serial.printf("[INFO] Paste this MAC into sensor receiverMac[]: %s\n",
                  WiFi.macAddress().c_str());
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

    // Irrigation + humidity. Pumps are serviced BEFORE the (blocking, ~1.5 s)
    // LoRa transmit so a run end is never delayed by more than one TX.
    serviceLoraRx();
    servicePumps();
    serviceSensorGatewayWiFi();
    serviceDhtUdp();
    serviceRemoteDhtTimeout();

    // Heartbeat so humidity / pump state reach the cloud even if no soil
    // sensor packet arrives.
    if (now - lastLoRaSend >= LORA_HEARTBEAT_MS) loraSendPending = true;

    // LoRa TX throttle
    if (loraSendPending && (now - lastLoRaSend >= LORA_SEND_INTERVAL)) {
        sendLoRaPacket();
        lastLoRaSend    = now;
        loraSendPending = false;
    }

    // OLED refresh
    if (now - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
        updateDisplay();
        lastDisplayUpdate = now;
    }

    // Yield briefly to the Wi-Fi stack; all application scheduling remains millis()-based.
    delay(1);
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

void setupESPNow() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(200);                       // let the radio settle

    esp_wifi_set_ps(WIFI_PS_NONE);    // critical: disable power save

    // Pin channel before init...
    esp_wifi_set_channel(ESP_NOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    Serial.printf("[WiFi] MAC: %s\n", WiFi.macAddress().c_str());
    Serial.printf("[WiFi] Channel: %d\n", ESP_NOW_CHANNEL);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESP-NOW] init failed");
        handleError("ESP-NOW Init Failed");
        while (1) delay(1000);
    }

    // ...and again after init, because esp_now_init() can reset it.
    esp_wifi_set_channel(ESP_NOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    esp_now_register_recv_cb(onDataRecv);
    Serial.println("[ESP-NOW] Ready");
}

// =========================================================================
//  ESP8266 DHT GATEWAY WIFI + UDP
// =========================================================================
void setupSensorGatewayWiFi() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.config(HELTEC_STATIC_IP, SENSOR_AP_IP, SENSOR_NETMASK);
    WiFi.begin(SENSOR_AP_SSID, SENSOR_AP_PASSWORD);
    lastWiFiAttempt = millis();
    wifiAttemptStarted = lastWiFiAttempt;
    wifiConnectPending = true;
    dhtUdp.begin(DHT_UDP_PORT);
    Serial.printf("[DHT-GW] Connecting to AP '%s' on channel %d; UDP port %u\n",
                  SENSOR_AP_SSID, SENSOR_AP_CHANNEL, DHT_UDP_PORT);
}

void serviceSensorGatewayWiFi() {
    uint32_t now = millis();
    if (WiFi.status() == WL_CONNECTED) {
        if (wifiConnectPending) {
            wifiConnectPending = false;
            Serial.printf("[DHT-GW] Connected, IP=%s, channel=%d\n",
                          WiFi.localIP().toString().c_str(), WiFi.channel());
        }
        return;
    }

    if (!wifiConnectPending && (now - lastWiFiAttempt >= WIFI_RETRY_MS)) {
        // Reissue association only while disconnected; never wait for it here.
        WiFi.disconnect(false, false);
        WiFi.begin(SENSOR_AP_SSID, SENSOR_AP_PASSWORD);
        lastWiFiAttempt = now;
        wifiAttemptStarted = now;
        wifiConnectPending = true;
        Serial.println("[DHT-GW] Wi-Fi reconnect attempt started");
    } else if (wifiConnectPending && now - wifiAttemptStarted >= WIFI_CONNECT_WAIT_MS) {
        // Let the next retry interval trigger a fresh attempt; do not reboot.
        wifiConnectPending = false;
        Serial.println("[DHT-GW] Association timeout; will retry");
    }
}

bool validateDhtPacket(const DhtUdpPacket &packet) {
    if (packet.magic != DHT_PACKET_MAGIC || packet.version != DHT_PACKET_VERSION) return false;
    if ((packet.flags & DHT_FLAG_VALID) == 0) return false;
    if (packet.humidityCentiPct < 0 || packet.humidityCentiPct > 10000) return false;
    if (packet.temperatureCentiC < -4000 || packet.temperatureCentiC > 8000) return false;
    if (haveDhtSequence && (int16_t)(packet.sequence - lastDhtSequence) <= 0) return false;
    return true;
}

void serviceDhtUdp() {
    int packetSize;
    while ((packetSize = dhtUdp.parsePacket()) > 0) {
        if (packetSize != (int)sizeof(DhtUdpPacket)) {
            while (dhtUdp.available()) dhtUdp.read();
            dhtPacketsRejected++;
            continue;
        }

        DhtUdpPacket packet;
        int received = dhtUdp.read((uint8_t *)&packet, sizeof(packet));
        while (dhtUdp.available()) dhtUdp.read();
        if (received != (int)sizeof(packet) || !validateDhtPacket(packet)) {
            dhtPacketsRejected++;
            continue;
        }

        humidityPct = (uint8_t)constrain((int)((packet.humidityCentiPct + 50) / 100), 0, 100);
        temperatureCentiC = packet.temperatureCentiC;
        lastDhtSequence = packet.sequence;
        haveDhtSequence = true;
        lastDhtPacketAt = millis();
        dhtLinkValid = true;
        dhtPacketsAccepted++;
    }
}

void serviceRemoteDhtTimeout() {
    if (dhtLinkValid && millis() - lastDhtPacketAt > DHT_LINK_TIMEOUT_MS) {
        dhtLinkValid = false;
        humidityPct = INVALID_HUMIDITY;
        temperatureCentiC = INT16_MIN;
        haveDhtSequence = false; // allow sender sequence to restart after ESP8266 reboot
        Serial.printf("[DHT-GW] Remote DHT stale; accepted=%lu rejected=%lu\n",
                      (unsigned long)dhtPacketsAccepted,
                      (unsigned long)dhtPacketsRejected);
        loraSendPending = true;
    }
}

// =========================================================================
//  ESP-NOW RX
// =========================================================================
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    (void)info;
    espNowRxCount++;

    if (len != (int)sizeof(SensorData)) {
        espNowRxDropped++;
        Serial.printf("[ESP-NOW] Size mismatch: got %d, expected %d\n",
                      len, (int)sizeof(SensorData));
        return;
    }

    SensorData received;
    memcpy(&received, data, sizeof(received));

    if (received.sensor_id < 1 || received.sensor_id > SENSOR_COUNT) {
        espNowRxDropped++;
        Serial.printf("[ESP-NOW] Bad sensor_id %d\n", received.sensor_id);
        return;
    }

    updateSensorData(&received);
    loraSendPending = true;
}

void updateSensorData(const SensorData *data) {
    uint8_t id = (uint8_t)data->sensor_id;

    sensors[id].moisture   = rawToMoisturePercent((uint16_t)data->raw_adc);
    sensors[id].battery_mv = (int16_t)data->battery_mv;
    sensors[id].seq_num    = (uint16_t)data->seq_num;
    sensors[id].last_seen  = millis();
    sensors[id].received   = true;

    if (sensors[id].moisture < PUMP_CFG[id - 1].thresholdPct) {
        if (sensors[id].lowCount < 255) sensors[id].lowCount++;
    } else {
        sensors[id].lowCount = 0;
    }

    if (data->battery_mv < 0) {
        Serial.printf("[DATA] S%d Raw=%4d Moisture=%3d%% Batt=-- Seq=%lu\n",
                      id, data->raw_adc, sensors[id].moisture,
                      (unsigned long)data->seq_num);
    } else {
        Serial.printf("[DATA] S%d Raw=%4d Moisture=%3d%% Batt=%4dmV Seq=%lu\n",
                      id, data->raw_adc, sensors[id].moisture,
                      data->battery_mv, (unsigned long)data->seq_num);
    }
}

// =========================================================================
//  LoRa TX
// =========================================================================
void sendLoRaPacket() {
    LoRaPayload payload;

    payload.sensor1_moisture = sensors[1].received ? sensors[1].moisture : INVALID_MOISTURE;
    payload.sensor2_moisture = sensors[2].received ? sensors[2].moisture : INVALID_MOISTURE;
    payload.sensor3_moisture = sensors[3].received ? sensors[3].moisture : INVALID_MOISTURE;
    payload.sensor1_seq      = sensors[1].received ? sensors[1].seq_num  : 0;
    payload.sensor2_seq      = sensors[2].received ? sensors[2].seq_num  : 0;
    payload.sensor3_seq      = sensors[3].received ? sensors[3].seq_num  : 0;
    payload.humidity         = humidityPct;
    payload.pump_flags       = pumpFlags();

    femTx();
    int state = radio.transmit((uint8_t *)&payload, sizeof(payload));
    femRx();
    rxFlag = false;
    radio.startReceive();

    if (state == RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] TX OK | S1:%3d%% S2:%3d%% S3:%3d%% H:%3d%% P:%d%d%d | RX=%lu drop=%lu\n",
                      payload.sensor1_moisture,
                      payload.sensor2_moisture,
                      payload.sensor3_moisture,
                      payload.humidity,
                      pumps[0].active, pumps[1].active, pumps[2].active,
                      (unsigned long)espNowRxCount,
                      (unsigned long)espNowRxDropped);
    } else {
        Serial.printf("[LoRa] TX FAILED (%d)\n", state);
    }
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
    return f;
}

// =========================================================================
//  OLED
// =========================================================================
void updateDisplay() {
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    char hbuf[16];
    display.drawStr(0, 10, "Pump v" FW_VERSION);
    if (humidityPct != INVALID_HUMIDITY) snprintf(hbuf, sizeof(hbuf), "H:%u%%", humidityPct);
    else                                 snprintf(hbuf, sizeof(hbuf), "H:--%%");
    display.drawStr(84, 10, hbuf);
    display.drawHLine(0, 12, 128);

    int y = 24;
    for (int id = 1; id <= SENSOR_COUNT; id++) {
        char buf[32];

        snprintf(buf, sizeof(buf), "S%d:", id);
        display.drawStr(0, y, buf);

        if (sensors[id].received) {
            snprintf(buf, sizeof(buf), "%3d%%", sensors[id].moisture);
            display.drawStr(24, y, buf);

            if (sensors[id].battery_mv >= 0) {
                snprintf(buf, sizeof(buf), "%4dmV", sensors[id].battery_mv);
            } else {
                snprintf(buf, sizeof(buf), "Seq:%u", sensors[id].seq_num);
            }
            display.drawStr(64, y, buf);
        } else {
            display.drawStr(24, y, "--%");
            display.drawStr(64, y, "Seq:--");
        }
        y += 12;
    }

    char pbuf[32];
    snprintf(pbuf, sizeof(pbuf), "P1:%s P2:%s P3:%s",
             pumps[0].active ? "ON" : "--",
             pumps[1].active ? "ON" : "--",
             pumps[2].active ? "ON" : "--");
    display.drawStr(0, 60, pbuf);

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
    if (!rxFlag) return;
    rxFlag = false;

    int len = radio.getPacketLength();
    if (len == (int)sizeof(ConfigPacket)) {
        ConfigPacket c;
        if (radio.readData((uint8_t *)&c, sizeof(c)) == RADIOLIB_ERR_NONE) handleConfig(c);
    } else {
        uint8_t junk[32];
        radio.readData(junk, min(len, (int)sizeof(junk)));
    }
    radio.startReceive();
}

// =========================================================================
//  UTILITIES
// =========================================================================
uint8_t rawToMoisturePercent(uint16_t raw) {
    int percent = map(raw, DRY_VALUE, WET_VALUE, 0, 100);
    return (uint8_t)constrain(percent, 0, 100);
}

void handleError(const char *msg) {
    Serial.printf("[ERROR] %s\n", msg);
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 20, "ERROR");
    display.drawStr(0, 34, msg);
    display.sendBuffer();
}