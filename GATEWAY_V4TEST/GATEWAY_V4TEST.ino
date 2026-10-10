/**
 * @file    Heltec_Firestore_Gateway.ino
 * @brief   LoRa -> Cloud Firestore bridge for Heltec WiFi LoRa 32 V4.3
 *          W5500 Ethernet (preferred), Wi-Fi fallback, MicroSD offline queue.
 * @version 1.3.5-COMPILE-FIXED
 *
 * IMPORTANT:
 * - Put secret.h beside this .ino before compiling.
 * - SD_CS is GPIO47 in this build.
 * - OLED_RST is GPIO21; GPIO47 is intentionally used for SD CS so SD
 *   transactions do not reset the OLED.
 * - Moisture values outside 0..100, including 0xFF, are normalized to 0%.
 * - Next task: Integrate BLE for bluetooth casting
 */

#include <Arduino.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <NetworkClientSecure.h>
#ifndef MAX_SOCK_NUM
#define MAX_SOCK_NUM 4
#endif
#include <Ethernet.h>
#include <Dns.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>

#ifndef ENABLE_DEBUG
#define ENABLE_DEBUG
#endif
#ifndef ENABLE_ERROR_STRING
#define ENABLE_ERROR_STRING
#endif
#define ENABLE_FIRESTORE
#define ENABLE_SERVICE_AUTH
#define ENABLE_ESP_SSLCLIENT
#ifndef SSLCLIENT_HALF_DUPLEX
#define SSLCLIENT_HALF_DUPLEX
#endif
#include <FirebaseClient.h>
#include <ArduinoJson.h>
#include "secret.h"

SET_LOOP_TASK_STACK_SIZE(24 * 1024);

// =============================== CONFIG ===============================
#define FW_VERSION          "1.6.0-HISTORY"

// 1 = print the first bytes of every HTTPS request (Authorization redacted).
// Set to 0 once Firestore writes are confirmed working.
#ifndef HTTP_TRACE
#define HTTP_TRACE          1
#endif
#define SERIAL_BAUD         115200

#define LORA_FREQ_MHZ       868.0
#define LORA_BW_KHZ         125.0
#define LORA_SF             12
#define LORA_CR             8
#define LORA_SYNC_WORD      0x12
#define LORA_POWER_DBM      14
#define LORA_PREAMBLE_LEN   8
#define LORA_TCXO_VOLTAGE   3.3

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

#define BUS_SCK             5
#define BUS_MOSI            6
#define BUS_MISO            7
#define W5500_CS            4
#define W5500_RST           3
#define SD_CS               47

#define W5500_VERSIONR_OK   0x04

#define SENSOR_COUNT        3
#define INVALID_MOISTURE    0xFF
#define INVALID_HUMIDITY    0xFF

#define DISPLAY_UPDATE_MS   1000UL
#define SENSOR_TIMEOUT_MS   30000UL
#define WIFI_RETRY_MS       10000UL
#define FLUSH_RETRY_MS      4000UL
#define NTP_RESYNC_MS       (6UL * 3600UL * 1000UL)
#define NTP_RETRY_MS        10000UL
#define NTP_REPLY_TIMEOUT_MS 2000UL
#define NTP_LOCAL_PORT      2390
#define NTP_UNIX_DELTA      2208988800UL
#define MIN_VALID_EPOCH     100000UL
#define CHECKPOINT_EVERY_N  25

#define ETH_POLL_MS         100UL
#define DHCP_TIMEOUT_MS     1500UL
#define DHCP_RESPONSE_MS    500UL
#define DHCP_RETRY_MS       10000UL
#define ETH_FAIL_LIMIT      3
#define ETH_PENALTY_MS      60000UL
#define FIRESTORE_TASK_TIMEOUT_MS 60000UL

#define ETH_SELFTEST        1

#define SD_MOUNT_HZ         4000000UL
#define SD_FAST_HZ          0UL
#define MAX_QUEUE_BYTES     2000000UL

// ---- Historical 10-minute averages -> /history/<device>/records/<windowStart> ----
#define HISTORY_COLLECTION          "history"
#define HISTORY_SUBCOLLECTION       "records"
#define HISTORY_WINDOW_S            600UL
#define HISTORY_MIN_EPOCH           1704067200UL  // 2024-01-01: clock must be NTP-synced
#define HISTORY_PARTIAL_GRACE_S     30UL          // first window after boot may start this late
#define HISTORY_UPLOAD_PARTIAL      0             // 1 = also upload the partial first window
#define HISTORY_MOISTURE_MASK       0x07          // bit0..2 = sensors 1..3 pooled into averageMoisture
#define HISTORY_FLUSH_RETRY_MS      4000UL
#define HISTORY_BAD_REQUEST_LIMIT   3             // drop a record after this many HTTP 400s
#define HISTORY_MAX_QUEUE_BYTES     1000000UL
#define HISTORY_RAM_SLOTS           12
#define HISTORY_LINE_MAX            96

#define RAM_QUEUE_SLOTS     16
#define RAM_LINE_MAX        224

static const char *QUEUE_FILE     = "/queue.jsonl";
static const char *QUEUE_TMP_FILE = "/queue.tmp";

// =============================== PACKET ===============================
typedef struct __attribute__((packed)) {
    uint8_t  sensor1_moisture;
    uint8_t  sensor2_moisture;
    uint8_t  sensor3_moisture;
    uint16_t sensor1_seq;
    uint16_t sensor2_seq;
    uint16_t sensor3_seq;
    uint8_t  humidity;
    uint8_t  pump_flags;
} LoRaPayload;

static_assert(sizeof(LoRaPayload) == 11,
              "LoRaPayload must be 11 bytes; check PUMP_NODE_TEST.ino");

// =============================== UPLINK CLIENT ===============================
// These objects are defined below the client wrapper. Forward declarations
// are required because UplinkClient::connect() uses them.
extern ESP_SSLClient ethTls;
extern bool ethLeased;

class UplinkClient : public Client {
public:
    void select(Client *next) {
        if (next == active) return;
        if (active) active->stop();
        active = next;
    }

    int connect(IPAddress ip, uint16_t port) override {
        int rc = active ? active->connect(ip, port) : 0;
        Serial.printf("[TLS] connect %s:%u -> %d\n",
                      ip.toString().c_str(), (unsigned)port, rc);
        return rc;
    }

    int connect(const char *host, uint16_t port) override {
        if (!active) return 0;

        // Ethernet: DO NOT resolve here and connect by IP. Connecting by IP makes
        // ESP_SSLClient start the TLS handshake without a server name (SNI), and
        // Google front ends answer such requests with an HTML "400 Bad Request".
        // ethTls.connect(host) -> ResolvingEthClient::connect(host) resolves the
        // name over the W5500 link AND keeps the hostname for SNI.
        traceNext = true;
        int rc = active->connect(host, port);
        Serial.printf("[TLS] connect %s:%u -> %d\n",
                      host, (unsigned)port, rc);
        return rc;
    }

    size_t write(uint8_t b) override { return active ? active->write(b) : 0; }
    size_t write(const uint8_t *buf, size_t len) override {
#if HTTP_TRACE
        if (traceNext && buf && len) { traceNext = false; traceTx(buf, len); }
#endif
        return active ? active->write(buf, len) : 0;
    }
    int available() override { return active ? active->available() : 0; }
    int read() override { return active ? active->read() : -1; }
    int read(uint8_t *buf, size_t len) override {
        return active ? active->read(buf, len) : -1;
    }
    int peek() override { return active ? active->peek() : -1; }
    void flush() override { if (active) active->flush(); }
    void stop() override {
        if (active) active->stop();
    }
    int availableForWrite() override {
        return active ? active->availableForWrite() : 0;
    }
    uint8_t connected() override {
        return active ? active->connected() : 0;
    }
    operator bool() override {
        return active && static_cast<bool>(*active);
    }
    using Print::write;

private:
    Client *active = nullptr;
    bool traceNext = false;

#if HTTP_TRACE
    // Print request line + headers of the first write on a connection.
    static void traceTx(const uint8_t *buf, size_t len) {
        String t;
        for (size_t i = 0; i < len && i < 700; i++) t += (char)buf[i];
        int a = t.indexOf("Authorization: Bearer ");
        if (a >= 0) {
            int e = t.indexOf('\r', a);
            t = t.substring(0, a + 22) + "<redacted>" +
                (e >= 0 ? t.substring(e) : String());
        }
        int body = t.indexOf("\r\n\r\n");
        if (body >= 0) t = t.substring(0, body + 4) + "<body...>";
        t.replace("\r", "\\r");
        Serial.printf("[HTTP-TX] (%u bytes in first write)\n%s\n",
                      (unsigned)len, t.c_str());
    }
#endif
};

// Ethernet client that resolves hostnames itself (via the DHCP-provided DNS)
// and then connects by IP, while the TLS layer above still sees the hostname.
class ResolvingEthClient : public EthernetClient {
public:
    using EthernetClient::connect;
    int connect(const char *host, uint16_t port) override {
        IPAddress ip;
        DNSClient dns;
        dns.begin(Ethernet.dnsServerIP());
        int drc = dns.getHostByName(host, ip);
        if (drc != 1) {
            Serial.printf("[TLS] DNS %s FAILED rc=%d\n", host, drc);
            return 0;
        }
        Serial.printf("[TLS] %s -> %s:%u (ETH DNS)\n",
                      host, ip.toString().c_str(), (unsigned)port);
        int rc = EthernetClient::connect(ip, port);
        Serial.printf("[TLS] connect %s:%u -> %d\n", host, (unsigned)port, rc);
        return rc;
    }
};

// =============================== GLOBALS ===============================
SPIClass loraSPI(HSPI);
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY, loraSPI);

U8G2_SSD1306_128X64_NONAME_F_HW_I2C
display(U8G2_R0, U8X8_PIN_NONE, OLED_SCL, OLED_SDA);

volatile bool loraFlag = false;
void IRAM_ATTR onLoraDio1() { loraFlag = true; }

struct LastPacketInfo {
    uint8_t moisture[SENSOR_COUNT + 1];
    uint16_t seq[SENSOR_COUNT + 1];
    uint8_t humidity;
    uint8_t pumpFlags;
    float rssi;
    float snr;
    uint32_t receivedAt;
    bool valid;
} lastPacket = {};

enum Uplink : uint8_t { UPLINK_NONE, UPLINK_ETH, UPLINK_WIFI };
Uplink activeLink = UPLINK_NONE;

byte ethMac[6] = {};
bool ethHwOk = false;
bool ethLinkUp = false;
bool ethLeased = false;
int lastRawLink = -1;
uint32_t lastEthPoll = 0;
uint32_t ethNextDhcpAt = 0;
uint32_t ethPenaltyUntil = 0;
uint8_t ethFailStreak = 0;

uint32_t lastWifiAttempt = 0;
bool wasConnected = false;

bool ntpSynced = false;
bool wifiSntpArmed = false;
bool ethNtpWaiting = false;
uint32_t lastNtpSync = 0;
uint32_t lastNtpAttempt = 0;
uint32_t ethNtpSentAt = 0;

ResolvingEthClient ethRaw;
EthernetUDP ethNtpUdp;

NetworkClientSecure wifiTls;
ESP_SSLClient ethTls;
UplinkClient uplinkClient;

ServiceAuth sa_auth(FIREBASE_CLIENT_EMAIL, FIREBASE_PROJECT_ID,
                    FIREBASE_PRIVATE_KEY, 3000);
FirebaseApp app;
using AsyncClient = AsyncClientClass;
AsyncClient aClient(uplinkClient);
Firestore::Documents Docs;

bool ethSelfTestDone = false;
bool firebaseStarted = false;
volatile bool firestoreBusy = false;
volatile bool firestoreVerifyPending = false;
volatile bool firestoreVerifyRequestPending = false;

enum FirestoreOpPhase : uint8_t { FS_OP_IDLE, FS_OP_PATCH, FS_OP_VERIFY };
volatile FirestoreOpPhase firestoreOpPhase = FS_OP_IDLE;
volatile bool firestoreTransportResetPending = false;
uint32_t firestoreVerifyTaskId = 0;
int verifyExpectedS1 = 0;
int verifyExpectedS2 = 0;
int verifyExpectedS3 = 0;
int verifyExpectedHumidity = -1;
bool verifyExpectedPump[3] = {false, false, false};
size_t pendingConsumedBytes = 0;
uint32_t activeTaskId = 0;
uint32_t firestoreSentAt = 0;
uint32_t firestoreCooldownUntil = 0;
static const uint32_t FIRESTORE_TLS_COOLDOWN_MS = 250UL;

Preferences prefs;
uint32_t nextRecordId = 1;
uint32_t recordsSinceCheckpt = 0;
uint32_t queuedCount = 0;
uint32_t droppedCount = 0;
uint32_t lastFlushAttempt = 0;
uint32_t lastDisplayUpdate = 0;

bool sdReady = false;
uint32_t queueHead = 0;
uint32_t deliveredSinceCkpt = 0;

char ramQueue[RAM_QUEUE_SLOTS][RAM_LINE_MAX];
uint8_t ramHead = 0;
uint8_t ramCount = 0;

// =============================== PROTOTYPES ===============================
void setupPins();
void setupDisplay();
void setupLoRa();
void setupSharedBus();
void setupSd();
uint8_t w5500ReadVersion();

const char *activeUplink();
bool isOnline();
String activeIp();
bool ethUsable();
bool ethPenalised();
void serviceEthernet();
void serviceWifi();
void serviceUplink();
void applyUplink(Uplink next);
void serviceTime();
void serviceEthNtp(bool due);
void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info);
void logKeySanity();
void logMemory(const char *where);
void logAuthWait();
void ethSelfTest();
String isoTimestampNow();
void startFirebaseIfReady();

void serviceLora();
void handlePacket(const LoRaPayload &p, float rssi, float snr);
uint32_t allocateRecordId();

bool queueAppend(const String &line);
bool queuePeekFirst(String &line, size_t &consumedBytes);
void queueRemoveFirst(size_t consumedBytes);
uint32_t queueCountLines();

bool sdQueueAppend(const String &line);
bool sdQueuePeekFirst(String &line, size_t &consumedBytes);
void sdQueueRemoveFirst(size_t consumedBytes);
uint32_t sdQueueCountLines();
bool sdQueueCompact();
void sdQueueReset();
void sdQueueRecover();

bool ramQueueAppend(const String &line);
bool ramQueuePeekFirst(String &line);
void ramQueuePop();

void noteUplinkFailure();
void tryFlushQueue();
void authDebugCallback(AsyncResult &aResult);
void firestoreCallback(AsyncResult &aResult);
void firestoreVerifyCallback(AsyncResult &aResult);
void serviceFirestoreVerifyRequest();
void resetFirestoreTransport();
void serviceFirestoreTransportReset();
void updateDisplay();
void handleError(const char *msg);

void historyBegin();
void serviceHistoryWindow();
void historyAddSample(const LoRaPayload &p);
void tryFlushHistory();

// =============================== SETUP ===============================
void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(1000);
    Serial.printf("\n[BOOT] Heltec Firestore Gateway v%s\n", FW_VERSION);

    setupPins();
    setupDisplay();
    setupLoRa();
    logKeySanity();

    prefs.begin("gwstate", false);
    nextRecordId = prefs.getUInt("nextId", 1);
    Serial.printf("[NVS] Resuming record id counter at %u\n",
                  (unsigned)nextRecordId);

    setupSharedBus();
    setupSd();
    historyBegin();

    Serial.printf("[QUEUE] %u record(s) pending from a previous session (%s)\n",
                  (unsigned)queuedCount, sdReady ? "SD" : "RAM only");

    wifiTls.setInsecure();

    ethTls.setClient(&ethRaw);
    ethTls.setInsecure();
    ethTls.setBufferSizes(4096, 1024);
    ethTls.setHandshakeTimeout(15);
    ethTls.setSessionTimeout(150);
    ethTls.setDebugLevel(2);

    aClient.setSyncSendTimeout(10);
    aClient.setSyncReadTimeout(15);
    aClient.setSessionTimeout(15);

    Serial.printf(
        "[ETH-TLS] Config: Arduino Ethernet.h, MAX_SOCK_NUM=%d, "
        "SSL buffers=4096/1024, local FirebaseClient API mode\n",
        MAX_SOCK_NUM);

    Serial.printf(
        "[Firestore] Config project=%s collection=%s device=%s database=(default)\n",
        FIREBASE_PROJECT_ID, FIRESTORE_COLLECTION, GATEWAY_DEVICE_ID);

    uint64_t chip = ESP.getEfuseMac();
    ethMac[0] = 0x02;
    for (int i = 0; i < 5; i++)
        ethMac[5 - i] = (uint8_t)(chip >> (8 * i));

    WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    lastWifiAttempt = millis();

    if (ethHwOk) {
        int st = (int)Ethernet.linkStatus();
        Serial.printf("[ETH] Initial PHY status: %s\n",
                      st == LinkON ? "LinkON" :
                      st == LinkOFF ? "LinkOFF" : "Unknown");
    }

    updateDisplay();
    Serial.println("[READY] Gateway initialized.");
}

// =============================== LOOP ===============================
void loop() {
    serviceLora();

    if (firebaseStarted) {
        app.loop();
        // FirebaseClient's Firestore service has its own async task pump.
        // Keep it serviced every loop turn; this is required by the library's
        // documented async Firestore examples and prevents stale task state.
        Docs.loop();
        time_t nowSec = time(nullptr);
        if (nowSec > (time_t)MIN_VALID_EPOCH)
            app.setTime(nowSec);
    }

    serviceUplink();
    serviceTime();
    serviceHistoryWindow();

#if ETH_SELFTEST
    if (!ethSelfTestDone && !firebaseStarted && activeLink == UPLINK_ETH) {
        ethSelfTestDone = true;
        ethSelfTest();
    }
#endif

    startFirebaseIfReady();
    serviceFirestoreTransportReset();
    tryFlushQueue();
    tryFlushHistory();
    serviceFirestoreVerifyRequest();
    logAuthWait();

    if (lastPacket.valid &&
        millis() - lastPacket.receivedAt > SENSOR_TIMEOUT_MS) {
        lastPacket.valid = false;
    }

    if (millis() - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
        updateDisplay();
        lastDisplayUpdate = millis();
    }
}

// =============================== HARDWARE ===============================
void setupPins() {
    pinMode(VEXT_PIN, OUTPUT);
    digitalWrite(VEXT_PIN, LOW);
    delay(10);

    pinMode(FEM_EN, OUTPUT);
    digitalWrite(FEM_EN, LOW);
    pinMode(FEM_PA, OUTPUT);
    digitalWrite(FEM_PA, LOW);

    pinMode(OLED_RST, OUTPUT);
    digitalWrite(OLED_RST, LOW);
    delay(10);
    digitalWrite(OLED_RST, HIGH);
    delay(10);
}

void setupDisplay() {
    Wire.begin(OLED_SDA, OLED_SCL);
    display.begin();
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 10, "Firestore GW Init...");
    display.sendBuffer();
    Serial.println("[OLED] Initialized");
}

void setupLoRa() {
    loraSPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

    Serial.print("[LoRa] Init SX1262... ");
    int state = radio.begin(
        LORA_FREQ_MHZ,
        LORA_BW_KHZ,
        LORA_SF,
        LORA_CR,
        LORA_SYNC_WORD,
        LORA_POWER_DBM,
        LORA_PREAMBLE_LEN,
        LORA_TCXO_VOLTAGE);

    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("FAILED (%d)\n", state);
        handleError("LoRa Init Failed");
        while (1) delay(1000);
    }

    radio.setDio2AsRfSwitch(true);
    radio.setCRC(true);
    radio.setDio1Action(onLoraDio1);

    state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] startReceive FAILED (%d)\n", state);
        handleError("LoRa RX Start Failed");
        while (1) delay(1000);
    }

    Serial.println("OK");
    Serial.printf("[LoRa] Listening on %.1f MHz SF%d BW%.0f kHz\n",
                  LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ);
}

uint8_t w5500ReadVersion() {
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(W5500_CS, LOW);
    SPI.transfer(0x00);
    SPI.transfer(0x39);
    SPI.transfer(0x00);
    uint8_t v = SPI.transfer(0x00);
    digitalWrite(W5500_CS, HIGH);
    SPI.endTransaction();
    return v;
}

void setupSharedBus() {
    pinMode(W5500_RST, OUTPUT);
    digitalWrite(W5500_RST, LOW);
    delay(10);
    digitalWrite(W5500_RST, HIGH);
    delay(250);

    SPI.begin(BUS_SCK, BUS_MISO, BUS_MOSI);

    pinMode(W5500_CS, OUTPUT);
    digitalWrite(W5500_CS, HIGH);

    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);

    Ethernet.init(W5500_CS);
    delay(200);

    uint8_t ver = w5500ReadVersion();
    ethHwOk = (ver == W5500_VERSIONR_OK);

    Serial.printf("[ETH] W5500 VERSIONR=0x%02X (%s)\n",
                  ver,
                  ethHwOk ? "OK" : "NOT DETECTED - Ethernet disabled");
}

void setupSd() {
    if (!SD.begin(SD_CS, SPI, SD_MOUNT_HZ) ||
        SD.cardType() == CARD_NONE) {
        Serial.println(
            "[SD] Mount failed - offline queue falls back to a small RAM ring");
        Serial.println(
            "[SD] (readings survive short outages only, not a reboot)");
        SD.end();
        return;
    }

#if SD_FAST_HZ > 0
    SD.end();
    if (!SD.begin(SD_CS, SPI, SD_FAST_HZ)) {
        Serial.println("[SD] Fast mount refused - reverting to safe clock");
        if (!SD.begin(SD_CS, SPI, SD_MOUNT_HZ)) {
            Serial.println("[SD] Re-mount failed - using RAM ring");
            return;
        }
    }
#endif

    uint8_t type = SD.cardType();
    const char *typeName =
        (type == CARD_MMC) ? "MMC" :
        (type == CARD_SD) ? "SDSC" :
        (type == CARD_SDHC) ? "SDHC/SDXC" : "UNKNOWN";

    Serial.printf("[SD] Mounted: type=%s size=%u MB\n",
                  typeName,
                  (unsigned)(SD.cardSize() / (1024ULL * 1024ULL)));

    sdReady = true;
    sdQueueRecover();
    queuedCount = queueCountLines();
}

// =============================== UPLINK ===============================
const char *activeUplink() {
    switch (activeLink) {
        case UPLINK_ETH:  return "ETH";
        case UPLINK_WIFI: return "WIFI";
        default:          return "NONE";
    }
}

bool isOnline() {
    return activeLink != UPLINK_NONE;
}

String activeIp() {
    if (activeLink == UPLINK_ETH)
        return Ethernet.localIP().toString();
    if (activeLink == UPLINK_WIFI)
        return WiFi.localIP().toString();
    return String("0.0.0.0");
}

bool ethUsable() {
    return ethHwOk && ethLinkUp && ethLeased;
}

bool ethPenalised() {
    return ethPenaltyUntil != 0 &&
           (int32_t)(ethPenaltyUntil - millis()) > 0;
}

void serviceEthernet() {
    if (!ethHwOk || millis() - lastEthPoll < ETH_POLL_MS) return;
    lastEthPoll = millis();

    int raw = (int)Ethernet.linkStatus();

    if (raw != lastRawLink) {
        lastRawLink = raw;
        Serial.printf("[ETH] PHY status: %s\n",
                      raw == LinkON ? "LinkON" :
                      raw == LinkOFF ? "LinkOFF" : "Unknown");
    }

    if (raw == LinkOFF) {
        if (ethLinkUp) {
            ethLinkUp = false;
            ethLeased = false;
            Serial.println("[ETH] Link down");
        }
        return;
    }

    if (!ethLinkUp) {
        ethLinkUp = true;
        ethNextDhcpAt = millis();
        Serial.println("[ETH] Link up");
    }

    if (!ethLeased) {
        if ((int32_t)(millis() - ethNextDhcpAt) < 0) return;

        Serial.println("[ETH] Requesting DHCP lease...");
        bool got =
            (Ethernet.begin(ethMac, DHCP_TIMEOUT_MS, DHCP_RESPONSE_MS) == 1);

        IPAddress none(0, 0, 0, 0);

        if (got &&
            Ethernet.localIP() != none &&
            Ethernet.dnsServerIP() != none) {
            ethLeased = true;
            Serial.printf("[ETH] Lease OK: IP=%s DNS=%s\n",
                          Ethernet.localIP().toString().c_str(),
                          Ethernet.dnsServerIP().toString().c_str());
        } else {
            ethNextDhcpAt = millis() + DHCP_RETRY_MS;
            Serial.println(got ?
                "[ETH] Lease has no DNS - not usable" :
                "[ETH] DHCP failed - will retry");
        }
        return;
    }

    uint8_t m = Ethernet.maintain();

    if (m == 1 || m == 3) {
        ethLeased = false;
        ethNextDhcpAt = millis();
        Serial.println("[ETH] Lease lost - re-requesting");
    }
}

void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info) {
    (void)event;
    Serial.printf("[WiFi] Disconnected, reason=%d\n",
                  (int)info.wifi_sta_disconnected.reason);
}

void serviceWifi() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!wasConnected) {
            wasConnected = true;
            Serial.printf("[WiFi] Connected, IP=%s\n",
                          WiFi.localIP().toString().c_str());
        }
        return;
    }

    if (wasConnected) {
        wasConnected = false;
        Serial.println("[WiFi] Connection lost - will retry.");
    }

    if (millis() - lastWifiAttempt >= WIFI_RETRY_MS) {
        lastWifiAttempt = millis();
        Serial.printf("[WiFi] Retrying connection (status=%d)...\n",
                      (int)WiFi.status());
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

void serviceUplink() {
    serviceEthernet();
    serviceWifi();

    bool wifiOk = (WiFi.status() == WL_CONNECTED);
    Uplink want = UPLINK_NONE;

    if (ethUsable() && !(ethPenalised() && wifiOk))
        want = UPLINK_ETH;
    else if (wifiOk)
        want = UPLINK_WIFI;

    if (want != activeLink)
        applyUplink(want);
}

void applyUplink(Uplink next) {
    Uplink prev = activeLink;

    if (prev == UPLINK_ETH) {
        ethTls.stop();
        ethRaw.stop();
    } else if (prev == UPLINK_WIFI) {
        wifiTls.stop();
    }

    if (next == UPLINK_ETH)
        uplinkClient.select(&ethTls);
    else if (next == UPLINK_WIFI)
        uplinkClient.select(&wifiTls);
    else
        uplinkClient.select(nullptr);

    activeLink = next;
    wifiSntpArmed = false;
    ethNtpWaiting = false;
    lastFlushAttempt = millis() - FLUSH_RETRY_MS;

    Serial.printf("[UPLINK] %s -> %s",
                  prev == UPLINK_ETH ? "ETH" :
                  prev == UPLINK_WIFI ? "WIFI" : "NONE",
                  activeUplink());

    if (isOnline())
        Serial.printf(" (IP=%s)", activeIp().c_str());

    Serial.println();
}

// =============================== TIME ===============================
void serviceTime() {
    if (!isOnline()) return;

    if (!ntpSynced &&
        time(nullptr) >= (time_t)MIN_VALID_EPOCH) {
        ntpSynced = true;
        lastNtpSync = millis();
        Serial.println("[NTP] Clock valid");
    }

    bool due =
        !ntpSynced ||
        (millis() - lastNtpSync > NTP_RESYNC_MS);

    if (activeLink == UPLINK_WIFI) {
        if (due && !wifiSntpArmed) {
            configTime(0, 0, "pool.ntp.org", "time.nist.gov");
            wifiSntpArmed = true;
            if (ntpSynced)
                lastNtpSync = millis();
        }
    } else {
        serviceEthNtp(due);
    }
}

void serviceEthNtp(bool due) {
    if (ethNtpWaiting) {
        int sz = ethNtpUdp.parsePacket();

        if (sz >= 48) {
            uint8_t pkt[48];
            ethNtpUdp.read(pkt, sizeof(pkt));
            ethNtpUdp.stop();
            ethNtpWaiting = false;

            uint32_t secs =
                ((uint32_t)pkt[40] << 24) |
                ((uint32_t)pkt[41] << 16) |
                ((uint32_t)pkt[42] << 8) |
                (uint32_t)pkt[43];

            if (secs > NTP_UNIX_DELTA + MIN_VALID_EPOCH) {
                struct timeval tv;
                tv.tv_sec = (time_t)(secs - NTP_UNIX_DELTA);
                tv.tv_usec = 0;
                settimeofday(&tv, nullptr);

                ntpSynced = true;
                lastNtpSync = millis();

                Serial.println("[NTP] Synced over Ethernet");
            }
        } else if (millis() - ethNtpSentAt > NTP_REPLY_TIMEOUT_MS) {
            ethNtpUdp.stop();
            ethNtpWaiting = false;
            Serial.println("[NTP] Ethernet query timed out");
        }
        return;
    }

    if (!due || millis() - lastNtpAttempt < NTP_RETRY_MS)
        return;

    lastNtpAttempt = millis();

    uint8_t req[48] = {0xE3};

    if (ethNtpUdp.begin(NTP_LOCAL_PORT) &&
        ethNtpUdp.beginPacket("pool.ntp.org", 123)) {
        ethNtpUdp.write(req, sizeof(req));

        if (ethNtpUdp.endPacket()) {
            ethNtpWaiting = true;
            ethNtpSentAt = millis();
            return;
        }
    }

    ethNtpUdp.stop();
}

String isoTimestampNow() {
    time_t now = time(nullptr);
    if (now < (time_t)MIN_VALID_EPOCH)
        return "";

    struct tm tmInfo;
    gmtime_r(&now, &tmInfo);

    char buf[25];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tmInfo);
    return String(buf);
}

// =============================== AUTH ===============================
void logKeySanity() {
    const char *k = FIREBASE_PRIVATE_KEY;
    size_t len = strlen(k);
    uint32_t newlines = 0;

    for (size_t i = 0; i < len; i++)
        if (k[i] == '\n') newlines++;

    bool begins =
        strncmp(k, "-----BEGIN PRIVATE KEY-----\n", 28) == 0;

    bool ends =
        len >= 26 &&
        strcmp(k + len - 26, "-----END PRIVATE KEY-----\n") == 0;

    bool escaped = strstr(k, "\\n") != nullptr;

    Serial.printf(
        "[KEY] len=%u newlines=%u begin=%s end=%s literal-\\n=%s "
        "(expect len~1704, newlines 28)\n",
        (unsigned)len,
        (unsigned)newlines,
        begins ? "ok" : "BAD",
        ends ? "ok" : "BAD",
        escaped ? "YES-BAD" : "no");

    if (begins && ends) {
        size_t body = len - newlines - 27 - 25;

        Serial.printf("[KEY] base64 body=%u chars -> %s\n",
                      (unsigned)body,
                      (body % 4 == 0) ? "ok" :
                      "CORRUPT (not a multiple of 4) - re-copy the key");
    }
}

void ethSelfTest() {
    const char *host = "oauth2.googleapis.com";

    Serial.println("[SELFTEST] ---- Ethernet TLS path to Google ----");
    Serial.printf("[SELFTEST] sockets=%d heap=%u maxblock=%u\n",
                  MAX_SOCK_NUM,
                  (unsigned)ESP.getFreeHeap(),
                  (unsigned)ESP.getMaxAllocHeap());

    IPAddress ip;
    DNSClient dns;
    dns.begin(Ethernet.dnsServerIP());

    uint32_t t = millis();
    int rc = dns.getHostByName(host, ip);

    Serial.printf("[SELFTEST] DNS rc=%d ip=%s (%lu ms)\n",
                  rc,
                  ip.toString().c_str(),
                  millis() - t);

    if (rc != 1) return;

    ethTls.stop();
    ethRaw.stop();
    delay(100);

    ethTls.setClient(&ethRaw);
    ethTls.setInsecure();
    ethTls.setBufferSizes(4096, 1024);
    ethTls.setHandshakeTimeout(15);

    t = millis();
    rc = ethTls.connect(ip, 443);

    Serial.printf("[SELFTEST] TLS-IP rc=%d (%lu ms)\n",
                  rc, millis() - t);

    if (rc != 1) {
        char err[128] = {};
        int e = ethTls.getLastSSLError(err, sizeof(err));
        Serial.printf("[SELFTEST] TLS error=%d %s\n", e, err);

        ethTls.stop();
        ethRaw.stop();

        Serial.println("[SELFTEST] FAIL: TLS over W5500");
        return;
    }

    Serial.println("[SELFTEST] TLS handshake OK");

    size_t n = ethTls.print(
        "GET / HTTP/1.1\r\n"
        "Host: oauth2.googleapis.com\r\n"
        "Connection: close\r\n\r\n");

    Serial.printf("[SELFTEST] HTTPS write=%u\n", (unsigned)n);

    uint32_t waitUntil = millis() + 5000UL;
    String firstLine;

    while (millis() < waitUntil) {
        if (ethTls.available()) {
            firstLine = ethTls.readStringUntil('\n');
            firstLine.trim();
            break;
        }
        delay(10);
    }

    if (firstLine.length()) {
        Serial.printf("[SELFTEST] HTTPS response: %s\n",
                      firstLine.c_str());
        Serial.println(
            "[SELFTEST] PASS: W5500 TCP + TLS + HTTPS are working");
    } else {
        Serial.println(
            "[SELFTEST] FAIL: TLS connected but no HTTPS response");
    }

    ethTls.stop();
    ethRaw.stop();

    Serial.println("[SELFTEST] ---- done ----");
}

void logAuthWait() {
    static uint32_t lastBeat = 0;

    if (!firebaseStarted ||
        app.ready() ||
        millis() - lastBeat < 5000UL)
        return;

    lastBeat = millis();

    Serial.printf(
        "[Firebase] Waiting for auth... queued tasks=%u tls=%s uplink=%s\n",
        (unsigned)aClient.taskCount(),
        uplinkClient.connected() ? "connected" : "not connected",
        activeUplink());
}

void logMemory(const char *where) {
    Serial.printf(
        "[MEM] %s: free=%u maxblock=%u loopstack_free=%u\n",
        where,
        (unsigned)ESP.getFreeHeap(),
        (unsigned)ESP.getMaxAllocHeap(),
        (unsigned)uxTaskGetStackHighWaterMark(nullptr));
}

void startFirebaseIfReady() {
    if (firebaseStarted ||
        !isOnline() ||
        time(nullptr) < (time_t)MIN_VALID_EPOCH)
        return;

    logMemory("before auth");

    app.setTime(time(nullptr));

    initializeApp(
        aClient,
        app,
        getAuth(sa_auth),
        authDebugCallback,
        "authTask");

    app.getApp<Firestore::Documents>(Docs);

    firebaseStarted = true;

    Serial.println("[Firebase] Auth started");
}

// =============================== LORA ===============================
void serviceLora() {
    if (!loraFlag) return;
    loraFlag = false;

    int len = radio.getPacketLength();

    if (len == sizeof(LoRaPayload)) {
        uint8_t buf[sizeof(LoRaPayload)];

        int state = radio.readData(buf, len);

        if (state == RADIOLIB_ERR_NONE) {
            LoRaPayload payload;
            memcpy(&payload, buf, sizeof(payload));

            handlePacket(payload,
                         radio.getRSSI(),
                         radio.getSNR());
        } else {
            Serial.printf("[LoRa] readData failed (%d)\n", state);
        }
    } else {
        uint8_t junk[64];

        radio.readData(
            junk,
            min(len, (int)sizeof(junk)));

        Serial.printf(
            "[LoRa] Ignored packet with unexpected length %d\n",
            len);
    }

    radio.startReceive();
}

// =============================== MOISTURE ===============================
static inline uint8_t normalizeMoisture(uint8_t value) {
    return (value <= 100) ? value : 0;
}

// =============================== PACKET HANDLING ===============================
void handlePacket(const LoRaPayload &p, float rssi, float snr) {
    const uint8_t s1 = normalizeMoisture(p.sensor1_moisture);
    const uint8_t s2 = normalizeMoisture(p.sensor2_moisture);
    const uint8_t s3 = normalizeMoisture(p.sensor3_moisture);

    historyAddSample(p);   // raw packet: validity judged before normalization

    lastPacket.moisture[1] = s1;
    lastPacket.moisture[2] = s2;
    lastPacket.moisture[3] = s3;

    lastPacket.seq[1] = p.sensor1_seq;
    lastPacket.seq[2] = p.sensor2_seq;
    lastPacket.seq[3] = p.sensor3_seq;

    lastPacket.humidity = p.humidity;
    lastPacket.pumpFlags = p.pump_flags;
    lastPacket.rssi = rssi;
    lastPacket.snr = snr;
    lastPacket.receivedAt = millis();
    lastPacket.valid = true;

    Serial.printf(
        "[LoRa] RX S1:%3d%% S2:%3d%% S3:%3d%% H:%3d%% P:%d%d%d "
        "RSSI:%.1f SNR:%.1f\n",
        s1, s2, s3,
        p.humidity,
        (p.pump_flags >> 0) & 1,
        (p.pump_flags >> 1) & 1,
        (p.pump_flags >> 2) & 1,
        rssi,
        snr);

    uint32_t rid = allocateRecordId();

    JsonDocument doc;

    doc["rid"] = rid;
    doc["s1"] = s1;
    doc["s2"] = s2;
    doc["s3"] = s3;
    doc["q1"] = p.sensor1_seq;
    doc["q2"] = p.sensor2_seq;
    doc["q3"] = p.sensor3_seq;
    doc["h"] = p.humidity;
    doc["pf"] = p.pump_flags;
    doc["rssi"] = rssi;
    doc["snr"] = snr;
    doc["up"] = millis();
    doc["ts"] = isoTimestampNow();

    String line;
    serializeJson(doc, line);

    if (queueAppend(line)) {
        queuedCount++;
    } else {
        droppedCount++;

        Serial.printf(
            "[QUEUE] Full or write failed - record r%u dropped "
            "(total dropped: %u)\n",
            (unsigned)rid,
            (unsigned)droppedCount);
    }
}

uint32_t allocateRecordId() {
    uint32_t id = nextRecordId++;

    if (++recordsSinceCheckpt >= CHECKPOINT_EVERY_N) {
        prefs.putUInt("nextId", nextRecordId);
        recordsSinceCheckpt = 0;
    }

    return id;
}

// =============================== QUEUE ===============================
bool queueAppend(const String &line) {
    return sdReady ?
        sdQueueAppend(line) :
        ramQueueAppend(line);
}

bool queuePeekFirst(String &line, size_t &consumedBytes) {
    if (sdReady)
        return sdQueuePeekFirst(line, consumedBytes);

    consumedBytes = 0;
    return ramQueuePeekFirst(line);
}

void queueRemoveFirst(size_t consumedBytes) {
    if (sdReady)
        sdQueueRemoveFirst(consumedBytes);
    else
        ramQueuePop();
}

uint32_t queueCountLines() {
    return sdReady ? sdQueueCountLines() : 0;
}

// =============================== SD QUEUE ===============================
bool sdQueueAppend(const String &line) {
    File f = SD.open(QUEUE_FILE, FILE_APPEND);
    if (!f) return false;

    if (f.size() > MAX_QUEUE_BYTES) {
        f.close();

        if (queueHead == 0 || !sdQueueCompact())
            return false;

        f = SD.open(QUEUE_FILE, FILE_APPEND);
        if (!f) return false;
    }

    size_t n = f.println(line);
    f.close();

    return n > 0;
}

bool sdQueuePeekFirst(String &line, size_t &consumedBytes) {
    if (!SD.exists(QUEUE_FILE))
        return false;

    File f = SD.open(QUEUE_FILE, FILE_READ);
    if (!f) return false;

    bool found = false;

    if (f.seek(queueHead)) {
        while (f.available()) {
            line = f.readStringUntil('\n');
            consumedBytes = f.position();
            line.trim();

            if (line.length() > 0) {
                found = true;
                break;
            }
        }
    }

    f.close();

    if (!found)
        sdQueueReset();

    return found;
}

void sdQueueRemoveFirst(size_t consumedBytes) {
    queueHead = (uint32_t)consumedBytes;

    File f = SD.open(QUEUE_FILE, FILE_READ);
    size_t total = f ? f.size() : 0;

    if (f) f.close();

    if (queueHead >= total) {
        sdQueueReset();
        return;
    }

    if (++deliveredSinceCkpt >= CHECKPOINT_EVERY_N) {
        prefs.putUInt("qhead", queueHead);
        deliveredSinceCkpt = 0;
    }
}

void sdQueueReset() {
    prefs.putUInt("qhead", 0);

    SD.remove(QUEUE_FILE);

    queueHead = 0;
    deliveredSinceCkpt = 0;
}

bool sdQueueCompact() {
    File src = SD.open(QUEUE_FILE, FILE_READ);
    if (!src) return false;

    if (!src.seek(queueHead)) {
        src.close();
        return false;
    }

    SD.remove(QUEUE_TMP_FILE);

    File tmp = SD.open(QUEUE_TMP_FILE, FILE_WRITE);

    if (!tmp) {
        src.close();
        return false;
    }

    uint8_t buf[512];
    bool ok = true;

    while (src.available()) {
        int n = src.read(buf, sizeof(buf));

        if (n <= 0)
            break;

        if (tmp.write(buf, (size_t)n) != (size_t)n) {
            ok = false;
            break;
        }
    }

    src.close();
    tmp.close();

    if (!ok) {
        SD.remove(QUEUE_TMP_FILE);
        return false;
    }

    prefs.putUInt("qhead", 0);

    SD.remove(QUEUE_FILE);

    if (!SD.rename(QUEUE_TMP_FILE, QUEUE_FILE)) {
        Serial.println(
            "[QUEUE] Compaction rename failed - queue.tmp kept "
            "for recovery at next boot");
        return false;
    }

    queueHead = 0;
    deliveredSinceCkpt = 0;

    Serial.println("[QUEUE] Compacted");
    return true;
}

uint32_t sdQueueCountLines() {
    if (!SD.exists(QUEUE_FILE))
        return 0;

    File f = SD.open(QUEUE_FILE, FILE_READ);
    if (!f) return 0;

    uint32_t n = 0;

    if (f.seek(queueHead)) {
        uint8_t buf[256];

        while (f.available()) {
            int r = f.read(buf, sizeof(buf));

            if (r <= 0)
                break;

            for (int i = 0; i < r; i++)
                if (buf[i] == '\n') n++;
        }
    }

    f.close();
    return n;
}

void sdQueueRecover() {
    bool haveQueue = SD.exists(QUEUE_FILE);
    bool haveTmp = SD.exists(QUEUE_TMP_FILE);

    if (haveTmp) {
        if (!haveQueue) {
            if (SD.rename(QUEUE_TMP_FILE, QUEUE_FILE)) {
                haveQueue = true;
                Serial.println(
                    "[QUEUE] Recovered interrupted compaction");
            }
        } else {
            SD.remove(QUEUE_TMP_FILE);
        }
    }

    queueHead = prefs.getUInt("qhead", 0);

    if (!haveQueue) {
        if (queueHead != 0)
            prefs.putUInt("qhead", 0);

        queueHead = 0;
        return;
    }

    File f = SD.open(QUEUE_FILE, FILE_READ);
    size_t size = f ? f.size() : 0;
    bool needsNewline = false;

    if (f && size > 0) {
        f.seek(size - 1);
        needsNewline = (f.read() != '\n');
    }

    if (f) f.close();

    if (queueHead > size)
        queueHead = 0;

    if (needsNewline) {
        File a = SD.open(QUEUE_FILE, FILE_APPEND);

        if (a) {
            a.print('\n');
            a.close();
        }
    }
}

// =============================== RAM QUEUE ===============================
bool ramQueueAppend(const String &line) {
    if (ramCount >= RAM_QUEUE_SLOTS ||
        line.length() >= RAM_LINE_MAX)
        return false;

    uint8_t idx =
        (ramHead + ramCount) % RAM_QUEUE_SLOTS;

    strlcpy(
        ramQueue[idx],
        line.c_str(),
        RAM_LINE_MAX);

    ramCount++;
    return true;
}

bool ramQueuePeekFirst(String &line) {
    if (ramCount == 0)
        return false;

    line = ramQueue[ramHead];
    return true;
}

void ramQueuePop() {
    if (ramCount == 0)
        return;

    ramHead =
        (ramHead + 1) % RAM_QUEUE_SLOTS;

    ramCount--;
}

// =============================== FIRESTORE ===============================
void noteUplinkFailure() {
    if (activeLink != UPLINK_ETH)
        return;

    if (++ethFailStreak >= ETH_FAIL_LIMIT) {
        ethFailStreak = 0;
        ethPenaltyUntil = millis() + ETH_PENALTY_MS;

        Serial.println(
            "[UPLINK] Repeated failures over ETH - preferring Wi-Fi for 60 s");
    }
}

void resetFirestoreTransport() {
    // Firestore/Google may close an HTTP keep-alive connection after a response.
    // Force the next operation to create a fresh TLS/TCP session. This is kept
    // local to the Firestore path; Ethernet/W5500, SD and LoRa configuration
    // are intentionally untouched.
    aClient.stopAsync(true);

    if (activeLink == UPLINK_ETH) {
        ethTls.stop();
        ethRaw.stop();
        delay(5);
        ethTls.setClient(&ethRaw);
        ethTls.setInsecure();
        ethTls.setBufferSizes(4096, 1024);
        ethTls.setHandshakeTimeout(15);
        ethTls.setSessionTimeout(150);
        uplinkClient.select(&ethTls);
    } else if (activeLink == UPLINK_WIFI) {
        wifiTls.stop();
        delay(5);
        uplinkClient.select(&wifiTls);
    }
}

void serviceFirestoreTransportReset() {
    if (!firestoreTransportResetPending) return;
    if (firestoreBusy) return;

    firestoreTransportResetPending = false;
    resetFirestoreTransport();
}

// -------------------------------------------------------------------------
// Firestore WRITE FIX
// -------------------------------------------------------------------------
// The previous implementation treated the asynchronous PATCH callback as the
// end of the operation and then immediately scheduled a second asynchronous
// GET. On the W5500 path this could produce a successful PATCH callback while
// the subsequent read-back still returned the previous document state.
//
// This version deliberately serializes the critical Firestore transaction:
//
//     fresh TLS -> synchronous PATCH -> check lastError()
//             -> fresh TLS -> synchronous GET -> verify stored fields
//
// Only the Firestore write/verification path is changed. The Ethernet/TLS,
// SD queue, LoRa and uplink-selection code remains unchanged.
// -------------------------------------------------------------------------

// -------------------------------------------------------------------------
// Raw Firestore REST PATCH.
// The [HTTP-TX] trace of v1.4.0 showed FirebaseClient emitting a request line
// that is cut off after ~326 characters of URL ("...pump3_a") with no
// " HTTP/1.1" - Google answers such a request with an HTML 400. The long
// updateMask query string is what makes the URL that long. We therefore send
// this one request ourselves, so the bytes on the wire are exactly known.
// Auth still comes from FirebaseClient (app.getToken()).
// -------------------------------------------------------------------------
static bool rawFirestorePatch(const String &docPath, const String &maskCsv,
                              const String &body, String &out, int &httpCode) {
    out = "";
    httpCode = 0;

    const String token = app.getToken();
    if (token.length() < 20) {
        Serial.println("[Firestore] RAW: no access token yet");
        return false;
    }

    String url = String("/v1/projects/") + FIREBASE_PROJECT_ID +
                 "/databases/(default)/documents/" + docPath + "?";
    bool first = true;
    int start = 0;
    while (start <= (int)maskCsv.length()) {
        int c = maskCsv.indexOf(',', start);
        String f = (c < 0) ? maskCsv.substring(start) : maskCsv.substring(start, c);
        if (f.length()) {
            if (!first) url += "&";
            url += "updateMask.fieldPaths=" + f;
            first = false;
        }
        if (c < 0) break;
        start = c + 1;
    }

#if HTTP_TRACE
    Serial.printf("[HTTP-TX] PATCH %s HTTP/1.1  (url=%u chars, body=%u bytes)\n",
                  url.c_str(), (unsigned)url.length(), (unsigned)body.length());
#endif

    String req;
    req.reserve(url.length() + token.length() + body.length() + 200);
    req  = "PATCH " + url + " HTTP/1.1\r\n";
    req += "Host: firestore.googleapis.com\r\n";
    req += "Authorization: Bearer " + token + "\r\n";
    req += "Content-Type: application/json\r\n";
    req += "Content-Length: " + String(body.length()) + "\r\n";
    req += "Connection: close\r\n\r\n";
    req += body;

    if (!uplinkClient.connect("firestore.googleapis.com", 443)) {
        Serial.println("[Firestore] RAW: connect failed");
        uplinkClient.stop();
        return false;
    }

    const uint8_t *ptr = (const uint8_t *)req.c_str();
    size_t left = req.length();
    uint32_t t0 = millis();
    while (left && millis() - t0 < 15000UL) {
        size_t n = uplinkClient.write(ptr, left);
        if (n == 0) { delay(5); continue; }
        ptr += n; left -= n;
    }
    if (left) {
        Serial.println("[Firestore] RAW: write timeout");
        uplinkClient.stop();
        return false;
    }

    String raw;
    raw.reserve(2048);
    t0 = millis();
    while (millis() - t0 < 20000UL) {
        while (uplinkClient.available()) {
            if (raw.length() < 12000) raw += (char)uplinkClient.read();
            else uplinkClient.read();
        }
        if (!uplinkClient.connected() && !uplinkClient.available()) break;
        delay(2);
    }
    uplinkClient.stop();

    if (!raw.startsWith("HTTP/1.")) {
        Serial.printf("[Firestore] RAW: bad/empty response (%u bytes)\n",
                      (unsigned)raw.length());
        return false;
    }
    httpCode = raw.substring(9, 12).toInt();

    int hdrEnd = raw.indexOf("\r\n\r\n");
    if (hdrEnd < 0) return false;
    String hdrs = raw.substring(0, hdrEnd);
    hdrs.toLowerCase();
    String b = raw.substring(hdrEnd + 4);

    if (hdrs.indexOf("transfer-encoding: chunked") >= 0) {
        String dec;
        int pos = 0;
        while (pos < (int)b.length()) {
            int nl = b.indexOf("\r\n", pos);
            if (nl < 0) break;
            long sz = strtol(b.substring(pos, nl).c_str(), nullptr, 16);
            if (sz <= 0) break;
            pos = nl + 2;
            dec += b.substring(pos, pos + sz);
            pos += sz + 2;
        }
        b = dec;
    }
    out = b;
    return true;
}

// HTTP status of the last failed write (0 = transport/library error).
static int lastWriteHttpCode = 0;

static bool isPermanentHttpError(int code) {
    // 4xx means the request itself was rejected; retrying the identical
    // request cannot succeed. 408/429 are transient.
    return code >= 400 && code < 500 && code != 408 && code != 429;
}

static bool firestorePatchRecord(
    const String &documentPath,
    const String &maskCsv,
    const String &bodyJson,
    int expectedS1,
    int expectedS2,
    int expectedS3,
    int expectedHumidity,
    const bool expectedPump[3]) {

    // FirestoreClient provides a synchronous overload for PATCH.  This is
    // intentionally used here instead of the callback overload.  The callback
    // version can report completion while the gateway is already moving on to
    // another transport operation; the synchronous overload does not return
    // until the HTTP response has been received and parsed by FirebaseClient.
    resetFirestoreTransport();

    Serial.printf(
        "[Firestore] WRITE PATCH path=%s link=%s expected=(%d,%d,%d,H=%d,P=%d%d%d)\n",
        documentPath.c_str(), activeUplink(),
        expectedS1, expectedS2, expectedS3, expectedHumidity,
        expectedPump[0] ? 1 : 0,
        expectedPump[1] ? 1 : 0,
        expectedPump[2] ? 1 : 0);

    lastWriteHttpCode = 0;
    const uint32_t started = millis();
    String response;
    int httpStatus = 0;
    const bool rawOk = rawFirestorePatch(documentPath, maskCsv, bodyJson,
                                         response, httpStatus);

    const int code = (rawOk && httpStatus == 200) ? 0
                   : (httpStatus ? httpStatus : -1);
    if (code != 0) {
        Serial.printf(
            "[Firestore] WRITE FAILED code=%d elapsed=%lu ms\n",
            code, (unsigned long)(millis() - started));

        lastWriteHttpCode = (code > 0) ? code : 0;

        if (response.length() > 0) {
            // Google error pages are ~1.5 KB of HTML - log only the useful part.
            String brief = response.substring(0, 160);
            brief.replace("\n", " ");
            Serial.printf(
                "[Firestore] WRITE ERROR PAYLOAD (%u bytes, first 160): %s\n",
                (unsigned)response.length(), brief.c_str());
        }
        return false;
    }

    if (response.length() == 0) {
        Serial.println("[Firestore] WRITE FAILED: empty successful response");
        return false;
    }

    // IMPORTANT: validate the document returned by PATCH itself.  A successful
    // HTTP status alone is not enough for this gateway.  Firestore PATCH returns
    // the committed document, so this is the authoritative write confirmation.
    JsonDocument json;
    DeserializationError err = deserializeJson(json, response);
    if (err) {
        Serial.printf(
            "[Firestore] WRITE FAILED: response JSON parse error: %s\n",
            err.c_str());
        Serial.printf("[Firestore] WRITE RESPONSE (%u bytes):\n%s\n",
                      (unsigned)response.length(), response.c_str());
        return false;
    }

    JsonObject fields = json["fields"].as<JsonObject>();
    if (fields.isNull()) {
        Serial.println("[Firestore] WRITE FAILED: response has no fields object");
        Serial.printf("[Firestore] WRITE RESPONSE (%u bytes):\n%s\n",
                      (unsigned)response.length(), response.c_str());
        return false;
    }

    auto readIntField = [&](const char *name, int fallback) -> int {
        JsonVariant v = fields[name]["integerValue"];
        if (v.isNull()) return fallback;
        return v.as<int>();
    };

    auto readBoolField = [&](const char *name, bool fallback) -> bool {
        JsonVariant v = fields[name]["booleanValue"];
        if (v.isNull()) return fallback;
        return v.as<bool>();
    };

    const int gotS1 = readIntField("sensor1_moisture", -9999);
    const int gotS2 = readIntField("sensor2_moisture", -9999);
    const int gotS3 = readIntField("sensor3_moisture", -9999);
    const int gotH = (expectedHumidity >= 0)
        ? readIntField("humidity", -9999)
        : -1;
    const bool gotP1 = readBoolField("pump1_active", false);
    const bool gotP2 = readBoolField("pump2_active", false);
    const bool gotP3 = readBoolField("pump3_active", false);

    const bool match =
        gotS1 == expectedS1 &&
        gotS2 == expectedS2 &&
        gotS3 == expectedS3 &&
        (expectedHumidity < 0 || gotH == expectedHumidity) &&
        gotP1 == expectedPump[0] &&
        gotP2 == expectedPump[1] &&
        gotP3 == expectedPump[2];

    Serial.printf(
        "[Firestore] WRITE RESPONSE STORED=(%d,%d,%d,H=%d,P=%d%d%d) expected=(%d,%d,%d,H=%d,P=%d%d%d)\n",
        gotS1, gotS2, gotS3, gotH,
        gotP1 ? 1 : 0, gotP2 ? 1 : 0, gotP3 ? 1 : 0,
        expectedS1, expectedS2, expectedS3, expectedHumidity,
        expectedPump[0] ? 1 : 0,
        expectedPump[1] ? 1 : 0,
        expectedPump[2] ? 1 : 0);

    if (!match) {
        Serial.println(
            "[Firestore] WRITE REJECTED: Firestore PATCH response does not match the queued record");
        Serial.printf("[Firestore] WRITE RESPONSE (%u bytes):\n%s\n",
                      (unsigned)response.length(), response.c_str());
        return false;
    }

    if (json["updateTime"].isNull()) {
        Serial.println(
            "[Firestore] WRITE WARNING: response has no updateTime; values still match");
    }

    Serial.printf(
        "[Firestore] WRITE COMMITTED + VERIFIED BY PATCH RESPONSE (%lu ms)\n",
        (unsigned long)(millis() - started));

    return true;
}


void tryFlushQueue() {
    if (firestoreCooldownUntil != 0) {
        if ((int32_t)(firestoreCooldownUntil - millis()) > 0)
            return;

        firestoreCooldownUntil = 0;
    }

    if (firestoreBusy) {
        // Kept as a safety guard for the existing gateway state machine. The
        // actual write/verify transaction below is synchronous and therefore
        // cannot overlap another Firestore write.
        return;
    }

    if (!isOnline()) return;
    if (!firebaseStarted || !app.ready()) return;
    if (queuedCount == 0) return;

    if (millis() - lastFlushAttempt < FLUSH_RETRY_MS)
        return;

    lastFlushAttempt = millis();

    String line;
    size_t consumed = 0;

    if (!queuePeekFirst(line, consumed)) {
        queuedCount = 0;
        return;
    }

    JsonDocument rec;
    DeserializationError err = deserializeJson(rec, line);

    if (err) {
        Serial.printf(
            "[QUEUE] Corrupt line dropped: %s\n",
            err.c_str());

        queueRemoveFirst(consumed);

        if (queuedCount > 0)
            queuedCount--;

        return;
    }

    String ts = rec["ts"] | "";

    Document<Values::Value> doc;
    String maskFields;
    bool haveField = false;

    int s1 = normalizeMoisture((uint8_t)(rec["s1"] | 0));
    int s2 = normalizeMoisture((uint8_t)(rec["s2"] | 0));
    int s3 = normalizeMoisture((uint8_t)(rec["s3"] | 0));

    doc.add(
        "sensor1_moisture",
        Values::Value(Values::IntegerValue(s1)));
    maskFields += "sensor1_moisture";
    haveField = true;

    doc.add(
        "sensor2_moisture",
        Values::Value(Values::IntegerValue(s2)));
    maskFields += ",sensor2_moisture";

    doc.add(
        "sensor3_moisture",
        Values::Value(Values::IntegerValue(s3)));
    maskFields += ",sensor3_moisture";

    int hum = rec["h"] | 255;

    // 255 means that the node had no valid humidity reading. In that case the
    // gateway intentionally leaves the existing Firestore humidity untouched.
    if (hum != INVALID_HUMIDITY) {
        if (haveField) maskFields += ",";

        doc.add(
            "humidity",
            Values::Value(Values::IntegerValue(hum)));

        maskFields += "humidity";
        haveField = true;
    }

    bool expectedPump[3] = {false, false, false};

    // Pump states are included only when the queued record contains pf.
    // Older SD records without pf therefore preserve existing cloud pump data.
    if (!rec["pf"].isNull()) {
        int pf = rec["pf"] | 0;

        static const char *pumpNames[3] = {
            "pump1_active",
            "pump2_active",
            "pump3_active"
        };

        for (int i = 0; i < 3; i++) {
            expectedPump[i] = ((pf >> i) & 1) != 0;

            if (haveField) maskFields += ",";

            doc.add(
                pumpNames[i],
                Values::Value(
                    Values::BooleanValue(expectedPump[i])));

            maskFields += pumpNames[i];
            haveField = true;
        }
    }

    if (ts.length() > 0) {
        if (haveField) maskFields += ",";

        doc.add(
            "timestamp",
            Values::Value(Values::TimestampValue(ts)));

        maskFields += "timestamp";
        haveField = true;
    }

    if (!haveField) {
        Serial.printf(
            "[Firestore] r%u has no valid fields - removing from queue\n",
            (unsigned)rec["rid"]);

        queueRemoveFirst(consumed);

        if (queuedCount > 0)
            queuedCount--;

        return;
    }

    // Firestore REST body (integerValue is a decimal STRING in the REST API).
    String bodyJson;
    {
        JsonDocument bj;
        JsonObject f = bj["fields"].to<JsonObject>();
        f["sensor1_moisture"]["integerValue"] = String(s1);
        f["sensor2_moisture"]["integerValue"] = String(s2);
        f["sensor3_moisture"]["integerValue"] = String(s3);
        if (hum != INVALID_HUMIDITY)
            f["humidity"]["integerValue"] = String(hum);
        if (!rec["pf"].isNull()) {
            static const char *pn[3] = {"pump1_active","pump2_active","pump3_active"};
            for (int i = 0; i < 3; i++)
                f[pn[i]]["booleanValue"] = expectedPump[i];
        }
        if (ts.length() > 0)
            f["timestamp"]["timestampValue"] = ts;
        serializeJson(bj, bodyJson);
    }

    String documentPath =
        String(FIRESTORE_COLLECTION) + "/" + GATEWAY_DEVICE_ID;

    Serial.printf(
        "[Firestore] TARGET project=%s database=(default) path=%s\n",
        FIREBASE_PROJECT_ID,
        documentPath.c_str());

    Serial.printf(
        "[Firestore] WRITE task=%u queue=%u link=%s fields=%s values=(%d,%d,%d,H=%d,P=%d%d%d)\n",
        (unsigned)(activeTaskId + 1),
        (unsigned)queuedCount,
        activeUplink(),
        maskFields.c_str(),
        s1, s2, s3,
        (hum != INVALID_HUMIDITY) ? hum : -1,
        expectedPump[0] ? 1 : 0,
        expectedPump[1] ? 1 : 0,
        expectedPump[2] ? 1 : 0);

    pendingConsumedBytes = consumed;
    activeTaskId++;
    firestoreSentAt = millis();
    firestoreBusy = true;
    firestoreOpPhase = FS_OP_PATCH;

    // The synchronous PATCH response is the commit proof. Firestore returns the
    // document as committed by the PATCH operation, so an additional immediate
    // GET is deliberately NOT used here. This removes the exact failure mode of
    // the old callback->GET chain where the GET could observe the pre-write state.
    const uint8_t MAX_WRITE_ATTEMPTS = 2;
    bool verified = false;

    for (uint8_t attempt = 1;
         attempt <= MAX_WRITE_ATTEMPTS && !verified;
         attempt++) {

        Serial.printf(
            "[Firestore] WRITE attempt %u/%u\n",
            (unsigned)attempt,
            (unsigned)MAX_WRITE_ATTEMPTS);

        verified = firestorePatchRecord(
            documentPath,
            maskFields,
            bodyJson,
            s1,
            s2,
            s3,
            (hum != INVALID_HUMIDITY) ? hum : -1,
            expectedPump);

        if (!verified && isPermanentHttpError(lastWriteHttpCode)) {
            Serial.printf(
                "[Firestore] HTTP %d is permanent - not retrying this request\n",
                lastWriteHttpCode);
            break;
        }

        if (!verified && attempt < MAX_WRITE_ATTEMPTS) {
            Serial.println(
                "[Firestore] WRITE not confirmed - forcing a fresh TLS session and retrying");
            resetFirestoreTransport();
            delay(25);
        }
    }

    if (verified) {
        queueRemoveFirst(pendingConsumedBytes);

        if (queuedCount > 0)
            queuedCount--;

        ethFailStreak = 0;
        firestoreCooldownUntil = millis() + FIRESTORE_TLS_COOLDOWN_MS;
        Serial.printf(
            "[Firestore] WRITE COMMITTED + VERIFIED; queue remaining=%u\n",
            (unsigned)queuedCount);
    } else {
        Serial.println(
            "[Firestore] WRITE NOT VERIFIED - record remains queued for retry");

        if (isPermanentHttpError(lastWriteHttpCode)) {
            // The link works (Google answered). Do not blame/flip the uplink;
            // back off so a bad request does not hammer the API.
            firestoreCooldownUntil = millis() + 30000UL;
        } else {
            noteUplinkFailure();
            firestoreCooldownUntil = millis() + FLUSH_RETRY_MS;
        }
    }

    firestoreVerifyPending = false;
    firestoreVerifyRequestPending = false;
    firestoreBusy = false;
    firestoreOpPhase = FS_OP_IDLE;
    firestoreTransportResetPending = true;
}

// =============================== HISTORY ===============================
// Firestore layout (separate from the real-time document):
//   /history/<GATEWAY_DEVICE_ID>                      device doc (never written here)
//   /history/<GATEWAY_DEVICE_ID>/records/<winStart>   one doc per completed window
// <winStart> = UTC epoch seconds of the window start, aligned to 600 s. The
// PATCH is an upsert on a deterministic path, so retries / reboots / replays
// of the same window can never create duplicates.
// Fields: averageMoisture(int) averageHumidity(int) pumpStatus(bool)
//         historyTimeStamp(timestamp = window END, UTC).
// pumpStatus is a boolean: true if ANY pump was on in ANY packet during the window.

struct HistoryWindow {
    bool     active;
    bool     partial;
    uint32_t start;
    uint32_t moistSum, moistCnt;
    uint32_t humSum, humCnt;
    uint8_t  pump;
};
static HistoryWindow hw = {};
static bool histFirstWindow = true;

static const char *HIST_FILE = "/history.jsonl";
static const char *HIST_TMP  = "/history.tmp";
static uint32_t histHead = 0;
static uint32_t histQueued = 0;
static uint32_t histDropped = 0;
static uint32_t lastHistFlush = 0;
static uint32_t histCooldownUntil = 0;
static uint8_t  histBadCount = 0;

static char histRam[HISTORY_RAM_SLOTS][HISTORY_LINE_MAX];
static uint8_t histRamHead = 0;
static uint8_t histRamCount = 0;

static String histIso(uint32_t e) {
    time_t t = (time_t)e;
    struct tm tmInfo;
    gmtime_r(&t, &tmInfo);
    char buf[25];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tmInfo);
    return String(buf);
}

// ---- local persistence (own file + own NVS key, independent of queue.jsonl) ----
static void histSdReset() {
    prefs.putUInt("hhead", 0);
    SD.remove(HIST_FILE);
    histHead = 0;
}

static bool histSdCompact() {
    File src = SD.open(HIST_FILE, FILE_READ);
    if (!src) return false;
    if (!src.seek(histHead)) { src.close(); return false; }

    SD.remove(HIST_TMP);
    File tmp = SD.open(HIST_TMP, FILE_WRITE);
    if (!tmp) { src.close(); return false; }

    uint8_t buf[256];
    bool ok = true;
    while (src.available()) {
        int n = src.read(buf, sizeof(buf));
        if (n <= 0) break;
        if (tmp.write(buf, (size_t)n) != (size_t)n) { ok = false; break; }
    }
    src.close();
    tmp.close();

    if (!ok) { SD.remove(HIST_TMP); return false; }

    prefs.putUInt("hhead", 0);
    SD.remove(HIST_FILE);
    histHead = 0;
    if (!SD.rename(HIST_TMP, HIST_FILE)) {
        Serial.println("[HIST] Compaction rename failed - history.tmp kept for recovery at boot");
        return false;
    }
    return true;
}

static bool histQueueAppend(const String &line) {
    if (!sdReady) {
        if (histRamCount >= HISTORY_RAM_SLOTS || line.length() >= HISTORY_LINE_MAX)
            return false;
        strlcpy(histRam[(histRamHead + histRamCount) % HISTORY_RAM_SLOTS],
                line.c_str(), HISTORY_LINE_MAX);
        histRamCount++;
        return true;
    }

    File f = SD.open(HIST_FILE, FILE_APPEND);
    if (!f) return false;

    if (f.size() > HISTORY_MAX_QUEUE_BYTES) {
        f.close();
        if (histHead == 0 || !histSdCompact()) return false;
        f = SD.open(HIST_FILE, FILE_APPEND);
        if (!f) return false;
    }

    size_t n = f.println(line);
    f.close();
    return n > 0;
}

static bool histQueuePeek(String &line, size_t &consumed) {
    if (!sdReady) {
        consumed = 0;
        if (histRamCount == 0) return false;
        line = histRam[histRamHead];
        return true;
    }

    if (!SD.exists(HIST_FILE)) return false;
    File f = SD.open(HIST_FILE, FILE_READ);
    if (!f) return false;

    bool found = false;
    if (f.seek(histHead)) {
        while (f.available()) {
            line = f.readStringUntil('\n');
            consumed = f.position();
            line.trim();
            if (line.length() > 0) { found = true; break; }
        }
    }
    f.close();

    if (!found) histSdReset();
    return found;
}

static void histQueueRemove(size_t consumed) {
    if (!sdReady) {
        if (histRamCount > 0) {
            histRamHead = (histRamHead + 1) % HISTORY_RAM_SLOTS;
            histRamCount--;
        }
        return;
    }

    histHead = (uint32_t)consumed;
    File f = SD.open(HIST_FILE, FILE_READ);
    size_t total = f ? f.size() : 0;
    if (f) f.close();

    if (histHead >= total) histSdReset();
    else prefs.putUInt("hhead", histHead);   // saved on every delivery (1 record / 10 min)
}

static uint32_t histSdCount() {
    if (!SD.exists(HIST_FILE)) return 0;
    File f = SD.open(HIST_FILE, FILE_READ);
    if (!f) return 0;

    uint32_t n = 0;
    if (f.seek(histHead)) {
        uint8_t buf[256];
        while (f.available()) {
            int r = f.read(buf, sizeof(buf));
            if (r <= 0) break;
            for (int i = 0; i < r; i++)
                if (buf[i] == '\n') n++;
        }
    }
    f.close();
    return n;
}

void historyBegin() {
    Serial.printf("[HIST] target=%s/%s/%s/<windowStart> window=%us moistureMask=0x%02X\n",
                  HISTORY_COLLECTION, GATEWAY_DEVICE_ID, HISTORY_SUBCOLLECTION,
                  (unsigned)HISTORY_WINDOW_S, (unsigned)HISTORY_MOISTURE_MASK);

    if (!sdReady) {
        Serial.println("[HIST] No SD - RAM ring only (lost on reboot)");
        return;
    }

    bool haveQ = SD.exists(HIST_FILE);
    if (SD.exists(HIST_TMP)) {
        if (!haveQ) {
            if (SD.rename(HIST_TMP, HIST_FILE)) {
                haveQ = true;
                Serial.println("[HIST] Recovered interrupted compaction");
            }
        } else {
            SD.remove(HIST_TMP);
        }
    }

    histHead = prefs.getUInt("hhead", 0);

    if (!haveQ) {
        if (histHead != 0) prefs.putUInt("hhead", 0);
        histHead = 0;
        return;
    }

    File f = SD.open(HIST_FILE, FILE_READ);
    size_t size = f ? f.size() : 0;
    bool needsNewline = false;
    if (f && size > 0) {
        f.seek(size - 1);
        needsNewline = (f.read() != '\n');
    }
    if (f) f.close();

    if (histHead > size) histHead = 0;

    if (needsNewline) {   // torn last line from a power cut; it will fail to parse and be dropped
        File a = SD.open(HIST_FILE, FILE_APPEND);
        if (a) { a.print('\n'); a.close(); }
    }

    histQueued = histSdCount();
    Serial.printf("[HIST] %u record(s) pending from a previous session\n",
                  (unsigned)histQueued);
}

// ---- 10-minute window accumulation ----
static void historyFinalizeWindow() {
    const uint32_t endEpoch = hw.start + HISTORY_WINDOW_S;

    if (hw.partial && !HISTORY_UPLOAD_PARTIAL) {
        Serial.printf("[HIST] Window %u partial (boot mid-window) - not recorded\n",
                      (unsigned)hw.start);
        return;
    }
    if (hw.moistCnt == 0) {
        Serial.printf("[HIST] Window %u had no valid moisture readings - not recorded\n",
                      (unsigned)hw.start);
        return;
    }

    // Round half up on non-negative integers.
    const uint32_t avgM = (hw.moistSum + hw.moistCnt / 2) / hw.moistCnt;

    JsonDocument d;
    d["w"] = hw.start;
    d["m"] = avgM;
    if (hw.humCnt > 0)
        d["h"] = (hw.humSum + hw.humCnt / 2) / hw.humCnt;   // omitted when no valid humidity
    d["pf"] = hw.pump;
    d["end"] = endEpoch;

    String line;
    serializeJson(d, line);

    if (histQueueAppend(line)) {
        histQueued++;
        Serial.printf("[HIST] Window %u closed: %s (queued=%u)\n",
                      (unsigned)hw.start, line.c_str(), (unsigned)histQueued);
    } else {
        histDropped++;
        Serial.printf("[HIST] Window %u could not be stored - dropped (total %u)\n",
                      (unsigned)hw.start, (unsigned)histDropped);
    }
}

void serviceHistoryWindow() {
    time_t now = time(nullptr);
    if (now < (time_t)HISTORY_MIN_EPOCH) return;   // no trustworthy clock yet
    const uint32_t n = (uint32_t)now;

    if (hw.active) {
        if (n >= hw.start + HISTORY_WINDOW_S) {
            historyFinalizeWindow();
            hw.active = false;
        } else if (n < hw.start) {
            Serial.println("[HIST] Clock stepped backwards - discarding open window");
            hw.active = false;
            histFirstWindow = true;
        }
    }

    if (!hw.active) {
        hw = HistoryWindow{};
        hw.active = true;
        hw.start = n - (n % HISTORY_WINDOW_S);
        hw.partial = histFirstWindow && (n - hw.start) > HISTORY_PARTIAL_GRACE_S;
        histFirstWindow = false;
    }
}

// Called with the RAW packet: validity is judged before normalizeMoisture(),
// which would turn 0xFF into a fake 0 %.
void historyAddSample(const LoRaPayload &p) {
    serviceHistoryWindow();
    if (!hw.active) return;

    const uint8_t raw[SENSOR_COUNT] = {
        p.sensor1_moisture, p.sensor2_moisture, p.sensor3_moisture
    };
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (!((HISTORY_MOISTURE_MASK >> i) & 1)) continue;
        if (raw[i] <= 100) { hw.moistSum += raw[i]; hw.moistCnt++; }
    }
    if (p.humidity <= 100) { hw.humSum += p.humidity; hw.humCnt++; }

    hw.pump |= (p.pump_flags & 0x07);   // OR: any pump on at any point in the window
}

// ---- upload (independent of tryFlushQueue; shares only the TLS transport) ----
static bool firestoreHistoryPatch(const String &docPath, const String &maskCsv,
                                  const String &body,
                                  int expM, int expH, bool expP) {
    resetFirestoreTransport();
    lastWriteHttpCode = 0;

    const uint32_t started = millis();
    String response;
    int httpStatus = 0;
    const bool rawOk = rawFirestorePatch(docPath, maskCsv, body, response, httpStatus);

    if (!rawOk || httpStatus != 200) {
        lastWriteHttpCode = httpStatus;
        Serial.printf("[HIST] PATCH FAILED http=%d elapsed=%lu ms\n",
                      httpStatus, (unsigned long)(millis() - started));
        if (response.length() > 0) {
            String brief = response.substring(0, 160);
            brief.replace("\n", " ");
            Serial.printf("[HIST] ERROR PAYLOAD (first 160): %s\n", brief.c_str());
        }
        return false;
    }

    JsonDocument json;
    if (deserializeJson(json, response)) {
        Serial.println("[HIST] PATCH response is not valid JSON");
        return false;
    }
    JsonObject fields = json["fields"].as<JsonObject>();
    if (fields.isNull()) {
        Serial.println("[HIST] PATCH response has no fields");
        return false;
    }

    auto getInt = [&](const char *name, int fallback) -> int {
        JsonVariant v = fields[name]["integerValue"];
        return v.isNull() ? fallback : v.as<int>();
    };

    const bool match =
        getInt("averageMoisture", -9999) == expM &&
        !fields["pumpStatus"]["booleanValue"].isNull() &&
        fields["pumpStatus"]["booleanValue"].as<bool>() == expP &&
        (expH < 0 || getInt("averageHumidity", -9999) == expH) &&
        !fields["historyTimeStamp"]["timestampValue"].isNull();

    if (!match) {
        Serial.println("[HIST] PATCH response does not match the queued record");
        return false;
    }

    Serial.printf("[HIST] PATCH committed + verified (%lu ms)\n",
                  (unsigned long)(millis() - started));
    return true;
}

void tryFlushHistory() {
    if (histQueued == 0) return;
    if (firestoreBusy) return;
    if (!isOnline() || !firebaseStarted || !app.ready()) return;

    // Honour the shared TLS cooldown but never extend it for the real-time path.
    if (firestoreCooldownUntil != 0 &&
        (int32_t)(firestoreCooldownUntil - millis()) > 0) return;
    if (histCooldownUntil != 0 &&
        (int32_t)(histCooldownUntil - millis()) > 0) return;
    if (millis() - lastHistFlush < HISTORY_FLUSH_RETRY_MS) return;
    lastHistFlush = millis();

    String line;
    size_t consumed = 0;
    if (!histQueuePeek(line, consumed)) {
        histQueued = 0;
        return;
    }

    JsonDocument rec;
    if (deserializeJson(rec, line) || rec["w"].isNull() ||
        rec["m"].isNull() || rec["end"].isNull()) {
        Serial.println("[HIST] Corrupt record dropped");
        histQueueRemove(consumed);
        if (histQueued > 0) histQueued--;
        return;
    }

    const uint32_t w = rec["w"].as<uint32_t>();
    const int m = rec["m"].as<int>();
    const bool haveH = !rec["h"].isNull();
    const int h = haveH ? rec["h"].as<int>() : -1;
    const bool pumpOn = (((int)(rec["pf"] | 0)) & 0x07) != 0;
    const String ts = histIso(rec["end"].as<uint32_t>());

    String mask = "averageMoisture";
    if (haveH) mask += ",averageHumidity";
    mask += ",pumpStatus,historyTimeStamp";

    String body;
    {
        JsonDocument bj;
        JsonObject f = bj["fields"].to<JsonObject>();
        f["averageMoisture"]["integerValue"] = String(m);   // REST integers are strings
        if (haveH) f["averageHumidity"]["integerValue"] = String(h);
        f["pumpStatus"]["booleanValue"] = pumpOn;
        f["historyTimeStamp"]["timestampValue"] = ts;
        serializeJson(bj, body);
    }

    const String docPath = String(HISTORY_COLLECTION) + "/" + GATEWAY_DEVICE_ID +
                           "/" + HISTORY_SUBCOLLECTION + "/" + String(w);

    Serial.printf("[HIST] UPLOAD %s link=%s queued=%u avgM=%d avgH=%d pump=%d ts=%s\n",
                  docPath.c_str(), activeUplink(), (unsigned)histQueued,
                  m, h, pumpOn ? 1 : 0, ts.c_str());

    firestoreBusy = true;
    const bool ok = firestoreHistoryPatch(docPath, mask, body, m, h, pumpOn);
    firestoreBusy = false;
    firestoreTransportResetPending = true;

    if (ok) {
        histQueueRemove(consumed);
        if (histQueued > 0) histQueued--;
        histBadCount = 0;
        ethFailStreak = 0;
        firestoreCooldownUntil = millis() + FIRESTORE_TLS_COOLDOWN_MS;
    } else if (lastWriteHttpCode == 400 && ++histBadCount >= HISTORY_BAD_REQUEST_LIMIT) {
        Serial.printf("[HIST] Record %u rejected with HTTP 400 x%u - dropped\n",
                      (unsigned)w, (unsigned)histBadCount);
        histQueueRemove(consumed);
        if (histQueued > 0) histQueued--;
        histDropped++;
        histBadCount = 0;
    } else if (isPermanentHttpError(lastWriteHttpCode)) {
        histCooldownUntil = millis() + 30000UL;   // own back-off; real-time path unaffected
    } else {
        noteUplinkFailure();
        histCooldownUntil = millis() + HISTORY_FLUSH_RETRY_MS;
    }
}

// -------------------------------------------------------------------------
// Legacy asynchronous callbacks are retained as inert compatibility hooks.
// The critical path intentionally uses the documented synchronous PATCH API and
// validates the committed document returned by Firestore before removing the
// SD queue record.
// -------------------------------------------------------------------------
void firestoreCallback(AsyncResult &aResult) {
    (void)aResult;
}

void serviceFirestoreVerifyRequest() {
    // Verification is now completed synchronously inside tryFlushQueue().
}

void firestoreVerifyCallback(AsyncResult &aResult) {
    (void)aResult;
}

// =============================== AUTH CALLBACK ===============================
void authDebugCallback(AsyncResult &aResult) {
    if (aResult.isEvent()) {
        Serial.printf(
            "[Auth] event: %s (code %d)\n",
            aResult.eventLog().message().c_str(),
            aResult.eventLog().code());
    }

    if (aResult.isDebug()) {
        Serial.printf(
            "[Auth] debug: %s\n",
            aResult.debug().c_str());
    }

    if (!aResult.isResult())
        return;

    if (aResult.isError()) {
        Serial.printf(
            "[Auth] FAILED code=%d msg=%s\n",
            aResult.error().code(),
            aResult.error().message().c_str());

        logMemory("auth failure");
    } else if (aResult.available()) {
        Serial.println("[Auth] Token refreshed OK");
    }
}

// =============================== OLED ===============================
void updateDisplay() {
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    display.drawStr(
        0, 9,
        "Firestore GW v" FW_VERSION);

    display.drawHLine(0, 11, 128);

    int y = 21;

    for (int id = 1; id <= SENSOR_COUNT; id++) {
        char buf[32];

        snprintf(buf, sizeof(buf), "S%d:", id);
        display.drawStr(0, y, buf);

        if (lastPacket.valid) {
            snprintf(
                buf, sizeof(buf),
                "%3d%%",
                lastPacket.moisture[id]);

            display.drawStr(24, y, buf);

            snprintf(
                buf, sizeof(buf),
                "q:%u",
                lastPacket.seq[id]);

            display.drawStr(64, y, buf);

            if ((lastPacket.pumpFlags >>
                 (id - 1)) & 1) {
                display.drawStr(112, y, "ON");
            }
        } else {
            display.drawStr(24, y, "  0%");
            display.drawStr(64, y, "q:--");
        }

        y += 10;
    }

    const char *linkName =
        (activeLink == UPLINK_ETH) ? "ETH" :
        (activeLink == UPLINK_WIFI) ? "WiFi" :
        "--";

    bool fbOk =
        firebaseStarted &&
        app.ready();

    char statusBuf[32];

    snprintf(
        statusBuf,
        sizeof(statusBuf),
        "Link:%-4s FB:%s",
        linkName,
        fbOk ? "OK" : "--");

    display.drawStr(0, y, statusBuf);

    y += 10;

    char queueBuf[32];

    snprintf(
        queueBuf,
        sizeof(queueBuf),
        "Q:%u D:%u %s",
        (unsigned)queuedCount,
        (unsigned)droppedCount,
        sdReady ? "SD" : "RAM");

    display.drawStr(0, y, queueBuf);

    if (lastPacket.valid &&
        lastPacket.humidity != INVALID_HUMIDITY) {

        char hBuf[12];

        snprintf(
            hBuf,
            sizeof(hBuf),
            "H:%u%%",
            lastPacket.humidity);

        display.drawStr(92, y, hBuf);
    }

    display.sendBuffer();
}

void handleError(const char *msg) {
    Serial.printf("[ERROR] %s\n", msg);

    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    display.drawStr(0, 20, "ERROR");
    display.drawStr(0, 34, msg);

    display.sendBuffer();
}
