/**
 * @file    Heltec_Firestore_Gateway.ino
 * @brief   LoRa -> Cloud Firestore bridge for Heltec WiFi LoRa 32 V4.3
 *          with W5500 Ethernet (preferred), Wi-Fi (fallback) and a
 *          MicroSD offline queue
 * @version 1.2.4-DNSFIX2
 *
 * Receives the 9-byte LoRaPayload broadcast by SENSOR_NODE_2.ino and
 * patches Cloud Firestore's sensors/IRR-12345 document with the latest
 * moisture readings. Every reading is appended to an offline queue first
 * (SD card; small RAM ring if no card is mounted) and drained to
 * Firestore whenever an uplink is available. Uplink priority is
 * Ethernet -> Wi-Fi -> offline. Nothing in loop() waits on a network
 * event; the few library calls that can block (DHCP, DNS, TLS connect)
 * are bounded and only issued when the link layer says they can succeed.
 *
 * ------------------------------------------------------------------
 * REQUIRED secret.h CONTENT  (unchanged from v1.1.0)
 * ------------------------------------------------------------------
 *   #define WIFI_SSID               "your-ssid"
 *   #define WIFI_PASSWORD           "your-pass"
 *
 *   #define FIREBASE_PROJECT_ID     "your-project-id"
 *   #define FIREBASE_CLIENT_EMAIL   "gw@your-project-id.iam.gserviceaccount.com"
 *   #define FIREBASE_PRIVATE_KEY    "-----BEGIN PRIVATE KEY-----\n...\n-----END PRIVATE KEY-----\n"
 *   #define FIRESTORE_DATABASE_ID   "(default)"
 *   #define FIRESTORE_COLLECTION    "sensors"
 *
 *   // Document ID that this gateway owns. One gateway = one doc.
 *   #define GATEWAY_DEVICE_ID       "IRR-12345"
 * ------------------------------------------------------------------
 *
 * ------------------------------------------------------------------
 * BUS LAYOUT
 * ------------------------------------------------------------------
 *   LoRa SX1262 : dedicated SPIClass loraSPI(HSPI)  SCK9 MOSI10 MISO11 NSS8
 *   W5500 + SD  : default SPI object                SCK5 MOSI6  MISO7
 *                 W5500 CS4 / RST3, SD CS21
 * The two buses are separate SPI peripherals, so LoRa RX never contends
 * with Ethernet or SD traffic.
 * ------------------------------------------------------------------
 *
 * The Firestore write is an explicit patch with a document mask, so the
 * fields owned by other devices (humidity, pump1_active, pump2_active,
 * pump3_active) are NEVER touched by this sketch.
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

// FirebaseClient (mobizt) feature flags - MUST precede the include.
// ENABLE_ESP_SSLCLIENT exposes the bundled BearSSL client that wraps any
// Arduino Client (here: EthernetClient).
// ESP_SSLClient prints nothing unless these two are defined at build time.
// Diagnostic only; remove once the Ethernet TLS path is stable.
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

// ServiceAuth signs the JWT with BearSSL RSA on the calling task's stack.
// The default 8 KB loop stack is marginal for that; 16 KB removes the risk.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);

// =========================================================================
//  CONFIGURATION
// =========================================================================
#define FW_VERSION          "1.2.4-FIRESTORE-TLS"
#define SERIAL_BAUD         115200

#define LORA_FREQ_MHZ       868.0
#define LORA_BW_KHZ         125.0
#define LORA_SF             12
#define LORA_CR             8
#define LORA_SYNC_WORD      0x12
#define LORA_POWER_DBM      14
#define LORA_PREAMBLE_LEN   8
#define LORA_TCXO_VOLTAGE   3.3

// Heltec WiFi LoRa 32 V4 / V4.3 pinout (SX1262 + SSD1306)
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
#define OLED_RST            21      // Board-fixed: wired to the panel's RESET
#define VEXT_PIN            36

// External W5500 + SD module, shared user bus (default SPI object)
#define BUS_SCK             5
#define BUS_MOSI            6
#define BUS_MISO            7
#define W5500_CS            4
#define W5500_RST           3
#define SD_CS               21      // Same net as OLED_RST - see setupPins()

#define W5500_VERSIONR_OK   0x04

#define SENSOR_COUNT        3
#define INVALID_MOISTURE    0xFF

#define DISPLAY_UPDATE_MS   1000UL
#define SENSOR_TIMEOUT_MS   30000UL
#define WIFI_RETRY_MS       10000UL
#define FLUSH_RETRY_MS      4000UL
#define NTP_RESYNC_MS       (6UL * 3600UL * 1000UL)
#define NTP_RETRY_MS        10000UL
#define NTP_REPLY_TIMEOUT_MS 2000UL
#define NTP_LOCAL_PORT      2390
#define NTP_UNIX_DELTA      2208988800UL   // seconds between 1900 and 1970
#define MIN_VALID_EPOCH     100000UL       // anything lower = clock not set
#define CHECKPOINT_EVERY_N  25

// Uplink management
#define ETH_POLL_MS         100UL     // link-state poll; a drop is seen within this
#define DHCP_TIMEOUT_MS     1500UL    // hard cap on one blocking DHCP attempt
#define DHCP_RESPONSE_MS    500UL
#define DHCP_RETRY_MS       10000UL
#define ETH_FAIL_LIMIT      3         // consecutive failed writes before ETH is shunned
#define ETH_PENALTY_MS      60000UL
#define FIRESTORE_TASK_TIMEOUT_MS 60000UL

// One-shot diagnostic: probes DNS, raw TCP and TLS to Google over Ethernet
// once, before Firebase auth starts. Blocking by design; set to 0 when done.
#define ETH_SELFTEST        1

// SD queue
#define SD_MOUNT_HZ         4000000UL
#define SD_FAST_HZ          0UL       // 0 = stay at SD_MOUNT_HZ; e.g. 20000000UL to try a remount
#define MAX_QUEUE_BYTES     2000000UL

// RAM fallback ring, used only when no SD card is mounted
#define RAM_QUEUE_SLOTS     16
#define RAM_LINE_MAX        192

static const char *QUEUE_FILE     = "/queue.jsonl";
static const char *QUEUE_TMP_FILE = "/queue.tmp";

// =========================================================================
//  WIRE FORMAT - must match SENSOR_NODE_2.ino's LoRaPayload exactly
// =========================================================================
typedef struct __attribute__((packed)) {
    uint8_t  sensor1_moisture;
    uint8_t  sensor2_moisture;
    uint8_t  sensor3_moisture;
    uint16_t sensor1_seq;
    uint16_t sensor2_seq;
    uint16_t sensor3_seq;
} LoRaPayload;

static_assert(sizeof(LoRaPayload) == 9,
              "LoRaPayload must be 9 bytes; check SENSOR_NODE_2.ino");

// =========================================================================
//  FORWARD GLOBALS USED BY UplinkClient
// =========================================================================
class ESP_SSLClient;
extern bool ethLeased;
extern ESP_SSLClient ethTls;

// =========================================================================
//  TYPES
// =========================================================================
enum Uplink : uint8_t { UPLINK_NONE, UPLINK_ETH, UPLINK_WIFI };

/**
 * Stable Client facade handed to FirebaseClient exactly once.
 *
 * FirebaseClient binds to a Client& at construction. Rather than rebuilding
 * the async client (and re-authenticating) on every uplink change, all I/O
 * is forwarded to whichever TLS stack is currently active. The auth token
 * is transport-independent, so it survives a switch untouched.
 * select() closes the outgoing socket so an in-flight task fails fast and
 * the record simply stays queued for the next attempt.
 */
class UplinkClient : public Client {
public:
    void select(Client *next) {
        if (next == active) return;
        if (active) active->stop();
        active = next;
    }

    int connect(IPAddress ip, uint16_t port) override {
        int rc = active ? active->connect(ip, port) : 0;
        Serial.printf("[TLS] connect %s:%u -> %d\n", ip.toString().c_str(), (unsigned)port, rc);
        return rc;
    }
    int connect(const char *host, uint16_t port) override {
        if (!active) return 0;

        // The W5500 path uses the same explicit DNS resolver as the self-test.
        // This avoids relying on the Ethernet library's hostname-connect path,
        // which is the exact path that was failing while raw IP TCP succeeded.
        if (active == &ethTls && ethLeased) {
            IPAddress ip;
            // Use the DNSClient class provided by the installed Arduino
            // Ethernet library. Dns.h is included above because DNSClient
            // is not exposed by Ethernet.h on this library version.
            DNSClient dns;
            dns.begin(Ethernet.dnsServerIP());
            int drc = dns.getHostByName(host, ip);
            if (drc != 1) {
                Serial.printf("[TLS] DNS %s FAILED rc=%d\n", host, drc);
                return 0;
            }
            Serial.printf("[TLS] %s -> %s:%u (ETH DNS)\n", host, ip.toString().c_str(), (unsigned)port);
            int rc = active->connect(ip, port);
            Serial.printf("[TLS] connect %s:%u -> %d\n", host, (unsigned)port, rc);
            return rc;
        }

        int rc = active->connect(host, port);
        Serial.printf("[TLS] connect %s:%u -> %d\n", host, (unsigned)port, rc);
        return rc;
    }
    size_t write(uint8_t b) override { return active ? active->write(b) : 0; }
    size_t write(const uint8_t *buf, size_t len) override { return active ? active->write(buf, len) : 0; }
    int available() override { return active ? active->available() : 0; }
    int read() override { return active ? active->read() : -1; }
    int read(uint8_t *buf, size_t len) override { return active ? active->read(buf, len) : -1; }
    int peek() override { return active ? active->peek() : -1; }
    void flush() override { if (active) active->flush(); }
    void stop() override {
        if (active) { Serial.println("[TLS] stop"); active->stop(); }
    }
    // Print's default returns 0 ("no room to write"); ESP_SSLClient overrides
    // it with its real buffer space, so it MUST be forwarded.
    int availableForWrite() override { return active ? active->availableForWrite() : 0; }
    uint8_t connected() override { return active ? active->connected() : 0; }
    operator bool() override { return active && static_cast<bool>(*active); }

    using Print::write;

private:
    Client *active = nullptr;
};

// =========================================================================
//  GLOBALS - radio / display
// =========================================================================
// RadioLib does NOT create its own bus: it drives whichever SPIClass it is
// given, and the caller must begin() it. LoRa gets its own peripheral so the
// default SPI object stays free for the verified W5500 + SD wiring.
SPIClass loraSPI(HSPI);
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY, loraSPI);

// Reset pin deliberately NOT given to U8g2: GPIO21 doubles as the SD chip
// select, so the library must never drive it. Reset is pulsed manually in
// setupPins().
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE, OLED_SCL, OLED_SDA);

volatile bool loraFlag = false;
void IRAM_ATTR onLoraDio1() { loraFlag = true; }

struct LastPacketInfo {
    uint8_t  moisture[SENSOR_COUNT + 1];
    uint16_t seq[SENSOR_COUNT + 1];
    float    rssi;
    float    snr;
    uint32_t receivedAt;
    bool     valid;
} lastPacket = {};

// =========================================================================
//  GLOBALS - uplinks (Ethernet / Wi-Fi) and time
// =========================================================================
Uplink   activeLink       = UPLINK_NONE;

// Ethernet state
byte     ethMac[6]        = {};
bool     ethHwOk          = false;   // W5500 answered VERSIONR at boot
bool     ethLinkUp        = false;   // PHY reports link
bool     ethLeased        = false;   // DHCP lease with a usable IP *and* DNS
int      lastRawLink      = -1;
uint32_t lastEthPoll      = 0;
uint32_t ethNextDhcpAt    = 0;
uint32_t ethPenaltyUntil  = 0;       // ETH avoided (if Wi-Fi is up) until then
uint8_t  ethFailStreak    = 0;

// Wi-Fi state
uint32_t lastWifiAttempt  = 0;
bool     wasConnected     = false;

// Time state
bool     ntpSynced        = false;
bool     wifiSntpArmed    = false;
bool     ethNtpWaiting    = false;
uint32_t lastNtpSync      = 0;
uint32_t lastNtpAttempt   = 0;
uint32_t ethNtpSentAt     = 0;

EthernetClient ethRaw;
EthernetUDP    ethNtpUdp;

// =========================================================================
//  GLOBALS - TLS stacks + Firebase / Firestore (mobizt FirebaseClient 2.x)
//
//  Wi-Fi   : core NetworkClientSecure (mbedTLS over lwIP sockets).
//  Ethernet: ESP_SSLClient (BearSSL) layered on EthernetClient. The core's
//            NetworkClientSecure cannot do this - it opens lwIP sockets
//            itself and has no way to wrap a foreign Client.
//  Both are reached through one UplinkClient so aClient never changes.
// =========================================================================
NetworkClientSecure wifiTls;
ESP_SSLClient       ethTls;
UplinkClient        uplinkClient;

ServiceAuth        sa_auth(FIREBASE_CLIENT_EMAIL, FIREBASE_PROJECT_ID,
                            FIREBASE_PRIVATE_KEY, 3000);
FirebaseApp        app;
using AsyncClient = AsyncClientClass;
AsyncClient        aClient(uplinkClient);
Firestore::Documents Docs;

bool          ethSelfTestDone      = false;
bool          firebaseStarted      = false;
volatile bool firestoreBusy        = false;
size_t        pendingConsumedBytes = 0;
uint32_t      activeTaskId         = 0;
uint32_t      firestoreSentAt      = 0;
bool          firestoreCleanupPending = false;
uint32_t      firestoreCleanupAt = 0;
uint32_t      firestoreCooldownUntil = 0;
static const uint32_t FIRESTORE_TLS_COOLDOWN_MS = 250UL;

// =========================================================================
//  GLOBALS - offline queue + record-id counter
// =========================================================================
Preferences prefs;
uint32_t    nextRecordId         = 1;
uint32_t    recordsSinceCheckpt  = 0;
uint32_t    queuedCount          = 0;
uint32_t    droppedCount         = 0;
uint32_t    lastFlushAttempt     = 0;
uint32_t    lastDisplayUpdate    = 0;

bool        sdReady              = false;
uint32_t    queueHead            = 0;   // byte offset of first undelivered line
uint32_t    deliveredSinceCkpt   = 0;

char        ramQueue[RAM_QUEUE_SLOTS][RAM_LINE_MAX];
uint8_t     ramHead              = 0;
uint8_t     ramCount             = 0;

// =========================================================================
//  PROTOTYPES
// =========================================================================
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
void serviceFirestoreTransportCleanup();
void authDebugCallback(AsyncResult &aResult);
void firestoreCallback(AsyncResult &aResult);
void updateDisplay();
void handleError(const char *msg);

// =========================================================================
//  SETUP
// =========================================================================
void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(1000);
    Serial.printf("\n[BOOT] Heltec Firestore Gateway v%s\n", FW_VERSION);

    setupPins();
    setupDisplay();
    setupLoRa();

    logKeySanity();

    // ---- record-id counter ----
    prefs.begin("gwstate", false);
    nextRecordId = prefs.getUInt("nextId", 1);
    Serial.printf("[NVS] Resuming record id counter at %u\n", (unsigned)nextRecordId);

    // ---- shared W5500 + SD bus. Order follows the verified bench test:
    //      W5500 reset -> bus init -> W5500 probe -> SD mount -> DHCP. ----
    setupSharedBus();
    setupSd();
    Serial.printf("[QUEUE] %u record(s) pending from a previous session (%s)\n",
                  (unsigned)queuedCount, sdReady ? "SD" : "RAM only");

    // ---- TLS stacks. setInsecure() is kept from v1.1.0: the server
    //      certificate is NOT validated on either path. For production,
    //      pin Google's root CA on both stacks. ----
    wifiTls.setInsecure();
    ethTls.setClient(&ethRaw);
    ethTls.setInsecure();
    // Match the FirebaseClient W5500 reference configuration: moderate
    // BearSSL buffers over the Arduino Ethernet Client.
    ethTls.setBufferSizes(4096, 1024);
    ethTls.setHandshakeTimeout(15);
    ethTls.setDebugLevel(2);
    Serial.printf("[ETH-TLS] Config: Arduino Ethernet.h, MAX_SOCK_NUM=%d, SSL buffers=4096/1024, DNSClient/Dns.h\n", MAX_SOCK_NUM);

    // MAC derived from the chip's eFuse MAC: unique per gateway, and marked
    // locally-administered (0x02) so it cannot collide with a real OUI.
    uint64_t chip = ESP.getEfuseMac();
    ethMac[0] = 0x02;
    for (int i = 0; i < 5; i++) ethMac[5 - i] = (uint8_t)(chip >> (8 * i));

    // ---- Wi-Fi is always started: it is the hot standby for Ethernet.
    //      begin() returns immediately; association completes in the
    //      background and is picked up by serviceUplink() in loop(). ----
    WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    lastWifiAttempt = millis();

    // No boot-time waiting: uplink selection, NTP and Firebase auth all
    // run from loop() as each prerequisite becomes true, while LoRa RX is
    // already live and readings are queued.
    if (ethHwOk) {
        int st = (int)Ethernet.linkStatus();
        Serial.printf("[ETH] Initial PHY status: %s\n",
                      st == LinkON ? "LinkON" : st == LinkOFF ? "LinkOFF" : "Unknown");
    }

    updateDisplay();
    Serial.println("[READY] Gateway initialized.");
}

// =========================================================================
//  LOOP  (no waiting on the network)
// =========================================================================
void loop() {
    serviceLora();   // first: the radio is the one thing that cannot wait

    if (firebaseStarted) {
        app.loop(); // pumps Firebase auth + async Firestore tasks
        // Keep FirebaseClient's JWT signer fed with the current wall clock.
        time_t nowSec = time(nullptr);
        if (nowSec > (time_t)MIN_VALID_EPOCH) app.setTime(nowSec);
    }

    serviceUplink();
    serviceTime();
#if ETH_SELFTEST
    if (!ethSelfTestDone && !firebaseStarted && activeLink == UPLINK_ETH) {
        ethSelfTestDone = true;
        ethSelfTest();
    }
#endif
    startFirebaseIfReady();
    serviceFirestoreTransportCleanup();
    tryFlushQueue();
    logAuthWait();

    if (lastPacket.valid && millis() - lastPacket.receivedAt > SENSOR_TIMEOUT_MS) {
        lastPacket.valid = false;
    }

    if (millis() - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
        updateDisplay();
        lastDisplayUpdate = millis();
    }
}

// =========================================================================
//  HARDWARE SETUP
// =========================================================================
void setupPins() {
    pinMode(VEXT_PIN, OUTPUT);
    digitalWrite(VEXT_PIN, LOW);   // enable OLED + sensor rail
    delay(10);

    // V4/V4.3 shares one antenna between the SX1262 and the ESP32-S3 Wi-Fi
    // radio. Leave the FEM disabled for RX-only operation, otherwise the
    // antenna is parked on the LoRa path and Wi-Fi association becomes
    // unreliable or silently fails.
    pinMode(FEM_EN, OUTPUT);
    digitalWrite(FEM_EN, LOW);
    pinMode(FEM_PA, OUTPUT);
    digitalWrite(FEM_PA, LOW);

    // GPIO21 is physically the OLED's RESET line AND the SD chip select.
    // Remapping OLED_RST in software cannot separate them - the copper is
    // fixed. So: pulse it once here for a clean panel reset, then let the SD
    // driver own it. See updateDisplay() for how the panel recovers after
    // SD transactions pull the line low.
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
        LORA_TCXO_VOLTAGE
    );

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

/**
 * Reads the W5500 VERSIONR register (0x0039, common block) with a raw SPI
 * transaction, identical to the bench test. 0x04 identifies a W5500 and
 * proves MISO/MOSI/SCK/CS wiring before the Ethernet library is involved.
 */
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
    // Hardware reset first: the W5500 must be in a known state before its
    // first SPI access.
    pinMode(W5500_RST, OUTPUT);
    digitalWrite(W5500_RST, LOW);  delay(10);
    digitalWrite(W5500_RST, HIGH); delay(250);

    // Begin the default SPI object exactly once, then park BOTH chip
    // selects high so neither device sees the other's traffic.
    SPI.begin(BUS_SCK, BUS_MISO, BUS_MOSI);
    pinMode(W5500_CS, OUTPUT); digitalWrite(W5500_CS, HIGH);
    pinMode(SD_CS,    OUTPUT); digitalWrite(SD_CS,    HIGH);

    Ethernet.init(W5500_CS);
    delay(200);

    uint8_t ver = w5500ReadVersion();
    ethHwOk = (ver == W5500_VERSIONR_OK);
    Serial.printf("[ETH] W5500 VERSIONR=0x%02X (%s)\n", ver,
                  ethHwOk ? "OK" : "NOT DETECTED - Ethernet disabled");
}

void setupSd() {
    // Mount slowly: the card shares the bus with a W5500 on jumper wires.
    if (!SD.begin(SD_CS, SPI, SD_MOUNT_HZ) || SD.cardType() == CARD_NONE) {
        Serial.println("[SD] Mount failed - offline queue falls back to a small RAM ring");
        Serial.println("[SD] (readings survive short outages only, not a reboot)");
        SD.end();
        return;
    }

#if SD_FAST_HZ > 0
    // Optional speed-up. A successful mount does not prove data integrity
    // at the higher clock, so fall back to the safe speed if it refuses.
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
    const char *typeName = (type == CARD_MMC)  ? "MMC"
                         : (type == CARD_SD)   ? "SDSC"
                         : (type == CARD_SDHC) ? "SDHC/SDXC"
                                               : "UNKNOWN";
    Serial.printf("[SD] Mounted: type=%s size=%u MB\n", typeName,
                  (unsigned)(SD.cardSize() / (1024ULL * 1024ULL)));

    sdReady = true;
    sdQueueRecover();
    queuedCount = queueCountLines();
}

// =========================================================================
//  UPLINK MANAGEMENT
//
//  Policy: ETH (link + DHCP lease + DNS) -> Wi-Fi -> none.
//  Wi-Fi is kept associated even while ETH is active so failover is
//  instant. serviceUplink() re-evaluates every pass; the only throttle is
//  the 100 ms PHY poll, so an unplugged cable is noticed almost at once.
// =========================================================================
const char *activeUplink() {
    switch (activeLink) {
        case UPLINK_ETH:  return "ETH";
        case UPLINK_WIFI: return "WIFI";
        default:          return "NONE";
    }
}

bool isOnline() { return activeLink != UPLINK_NONE; }

String activeIp() {
    if (activeLink == UPLINK_ETH)  return Ethernet.localIP().toString();
    if (activeLink == UPLINK_WIFI) return WiFi.localIP().toString();
    return String("0.0.0.0");
}

bool ethUsable() { return ethHwOk && ethLinkUp && ethLeased; }

bool ethPenalised() {
    return ethPenaltyUntil != 0 && (int32_t)(ethPenaltyUntil - millis()) > 0;
}

void serviceEthernet() {
    if (!ethHwOk || millis() - lastEthPoll < ETH_POLL_MS) return;
    lastEthPoll = millis();

    int raw = (int)Ethernet.linkStatus();
    if (raw != lastRawLink) {
        lastRawLink = raw;
        Serial.printf("[ETH] PHY status: %s\n",
                      raw == LinkON ? "LinkON" : raw == LinkOFF ? "LinkOFF" : "Unknown");
    }

    // "Unknown" means the library could not read the PHY register; the
    // bench-verified path (DHCP without a link check) is tried in that case
    // rather than silently never using Ethernet.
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
        ethNextDhcpAt = millis();   // ask for a lease straight away
        Serial.println("[ETH] Link up");
    }

    if (!ethLeased) {
        if ((int32_t)(millis() - ethNextDhcpAt) < 0) return;

        // Bounded blocking (DHCP_TIMEOUT_MS) and only with a live link.
        // The Ethernet library offers no non-blocking DHCP start.
        Serial.println("[ETH] Requesting DHCP lease...");
        bool got = (Ethernet.begin(ethMac, DHCP_TIMEOUT_MS, DHCP_RESPONSE_MS) == 1);
        IPAddress none(0, 0, 0, 0);
        if (got && Ethernet.localIP() != none && Ethernet.dnsServerIP() != none) {
            ethLeased = true;
            Serial.printf("[ETH] Lease OK: IP=%s DNS=%s\n",
                          Ethernet.localIP().toString().c_str(),
                          Ethernet.dnsServerIP().toString().c_str());
        } else {
            // An IP without DNS is useless for TLS-by-hostname, so treat it
            // as "no lease" and let Wi-Fi carry the traffic meanwhile.
            ethNextDhcpAt = millis() + DHCP_RETRY_MS;
            Serial.println(got ? "[ETH] Lease has no DNS - not usable"
                               : "[ETH] DHCP failed - will retry");
        }
        return;
    }

    // Renew/rebind as required. Return codes 1 (renew failed) and
    // 3 (rebind failed) mean the lease is gone.
    uint8_t m = Ethernet.maintain();
    if (m == 1 || m == 3) {
        ethLeased = false;
        ethNextDhcpAt = millis();
        Serial.println("[ETH] Lease lost - re-requesting");
    }
}

void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info) {
    (void)event;
    // Reason codes: 2 auth expired, 15 4-way handshake timeout (wrong
    // password), 200 beacon timeout, 201 no AP found, 202 auth fail,
    // 203 assoc fail.
    Serial.printf("[WiFi] Disconnected, reason=%d\n", (int)info.wifi_sta_disconnected.reason);
}

void serviceWifi() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!wasConnected) {
            wasConnected = true;
            Serial.printf("[WiFi] Connected, IP=%s\n", WiFi.localIP().toString().c_str());
        }
        return;
    }

    if (wasConnected) {
        wasConnected = false;
        Serial.println("[WiFi] Connection lost - will retry.");
    }

    if (millis() - lastWifiAttempt >= WIFI_RETRY_MS) {
        lastWifiAttempt = millis();
        Serial.printf("[WiFi] Retrying connection (status=%d)...\n", (int)WiFi.status());
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

void serviceUplink() {
    serviceEthernet();
    serviceWifi();

    bool wifiOk = (WiFi.status() == WL_CONNECTED);
    Uplink want = UPLINK_NONE;

    // ETH wins unless recent writes over it kept failing (link + lease but
    // no route to the Internet) AND Wi-Fi is there to take over.
    if (ethUsable() && !(ethPenalised() && wifiOk)) want = UPLINK_ETH;
    else if (wifiOk)                                 want = UPLINK_WIFI;

    if (want != activeLink) applyUplink(want);
}

void applyUplink(Uplink next) {
    Uplink prev = activeLink;

    // Leaving Ethernet: hard-close the raw socket first. A graceful TLS
    // close_notify over a dead cable would wait on a peer that is gone.
    if (prev == UPLINK_ETH) ethRaw.stop();

    if (next == UPLINK_ETH)       uplinkClient.select(&ethTls);
    else if (next == UPLINK_WIFI) uplinkClient.select(&wifiTls);
    else                          uplinkClient.select(nullptr);

    activeLink = next;
    wifiSntpArmed = false;                        // re-arm SNTP on the new path
    ethNtpWaiting = false;
    lastFlushAttempt = millis() - FLUSH_RETRY_MS; // try the fresh path at once

    Serial.printf("[UPLINK] %s -> %s",
                  prev == UPLINK_ETH ? "ETH" : prev == UPLINK_WIFI ? "WIFI" : "NONE",
                  activeUplink());
    if (isOnline()) Serial.printf(" (IP=%s)", activeIp().c_str());
    Serial.println();
}

// =========================================================================
//  TIME
//
//  Wi-Fi     : lwIP SNTP via configTime().
//  Ethernet  : configTime() cannot help - lwIP knows nothing about the
//              W5500 - so a one-shot SNTP query over EthernetUDP sets the
//              system clock with settimeofday(). Either way, time(nullptr)
//              is the single source the rest of the sketch reads.
// =========================================================================
void serviceTime() {
    if (!isOnline()) return;

    if (!ntpSynced && time(nullptr) >= (time_t)MIN_VALID_EPOCH) {
        ntpSynced = true;
        lastNtpSync = millis();
        Serial.println("[NTP] Clock valid");
    }

    bool due = !ntpSynced || (millis() - lastNtpSync > NTP_RESYNC_MS);

    if (activeLink == UPLINK_WIFI) {
        if (due && !wifiSntpArmed) {
            configTime(0, 0, "pool.ntp.org", "time.nist.gov");
            wifiSntpArmed = true;
            if (ntpSynced) lastNtpSync = millis();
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

            // Transmit timestamp seconds: bytes 40..43, big-endian.
            uint32_t secs = ((uint32_t)pkt[40] << 24) | ((uint32_t)pkt[41] << 16) |
                            ((uint32_t)pkt[42] << 8)  |  (uint32_t)pkt[43];
            if (secs > NTP_UNIX_DELTA + MIN_VALID_EPOCH) {
                struct timeval tv;
                tv.tv_sec  = (time_t)(secs - NTP_UNIX_DELTA);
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

    if (!due || millis() - lastNtpAttempt < NTP_RETRY_MS) return;
    lastNtpAttempt = millis();

    uint8_t req[48] = { 0xE3 };   // LI=3 (unsynchronised), VN=4, mode=3 (client)
    if (ethNtpUdp.begin(NTP_LOCAL_PORT) &&
        ethNtpUdp.beginPacket("pool.ntp.org", 123)) {   // DNS lookup happens here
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
    if (now < (time_t)MIN_VALID_EPOCH) return "";
    struct tm tmInfo;
    gmtime_r(&now, &tmInfo);
    char buf[25];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tmInfo);
    return String(buf);
}

/**
 * Firebase auth is started only once an uplink AND a valid clock exist.
 * A JWT signed at time=0 is rejected by Google (code=-119), so deferring
 * removes that failure mode instead of retrying through it.
 */
/**
 * Prints facts about FIREBASE_PRIVATE_KEY (never the key itself). A valid
 * PEM from the service-account JSON has real newlines, not the two-character
 * text "\n". If that escape survives into the string, BearSSL cannot decode
 * it and auth fails with code -110.
 */
void logKeySanity() {
    const char *k = FIREBASE_PRIVATE_KEY;
    size_t len = strlen(k);
    uint32_t newlines = 0;
    for (size_t i = 0; i < len; i++) if (k[i] == '\n') newlines++;

    bool begins = strncmp(k, "-----BEGIN PRIVATE KEY-----\n", 28) == 0;
    bool ends   = len >= 26 && strcmp(k + len - 26, "-----END PRIVATE KEY-----\n") == 0;
    bool escaped = strstr(k, "\\n") != nullptr;   // literal backslash + 'n'

    Serial.printf("[KEY] len=%u newlines=%u begin=%s end=%s literal-\\n=%s (expect len~1704, newlines 28)\n",
                  (unsigned)len, (unsigned)newlines, begins ? "ok" : "BAD",
                  ends ? "ok" : "BAD", escaped ? "YES-BAD" : "no");

    // Base64 is always a multiple of 4 characters. Header (27) + footer (25)
    // + newlines are not part of it. A remainder means a stray or missing
    // character was introduced when the key was pasted.
    if (begins && ends) {
        size_t body = len - newlines - 27 - 25;
        Serial.printf("[KEY] base64 body=%u chars -> %s\n", (unsigned)body,
                      (body % 4 == 0) ? "ok" : "CORRUPT (not a multiple of 4) - re-copy the key");
    }
}

/**
 * Splits "can we reach Google over the W5500?" into three layers so a
 * failure is attributable: DNS, then a plain TCP connect, then TLS.
 */
void ethSelfTest() {
    const char *host = "oauth2.googleapis.com";
    Serial.println("[SELFTEST] ---- Ethernet TLS path to Google ----");
    Serial.printf("[SELFTEST] sockets=%d heap=%u maxblock=%u\n",
                  MAX_SOCK_NUM, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());

    IPAddress ip;
    // Resolve through the DNSClient class from the installed Arduino
    // Ethernet library. EthernetClass::hostByName() is NOT available
    // in the library version installed on this PC.
    DNSClient dns;
    dns.begin(Ethernet.dnsServerIP());
    uint32_t t = millis();
    int rc = dns.getHostByName(host, ip);
    Serial.printf("[SELFTEST] DNS   rc=%d ip=%s (%lu ms)\n", rc, ip.toString().c_str(), millis() - t);
    if (rc != 1) return;

    // IMPORTANT: resolve DNS ourselves and feed the IP to the SSL client.
    // Ethernet_Generic's hostname path is bypassed. ESP_SSLClient supports
    // connect(IPAddress, port) directly and the TLS layer is still performed.
    ethTls.stop();
    ethRaw.stop();
    delay(100);
    ethTls.setClient(&ethRaw);
    ethTls.setInsecure();
    ethTls.setBufferSizes(4096, 1024);
    ethTls.setHandshakeTimeout(15);

    t = millis();
    rc = ethTls.connect(ip, 443);
    Serial.printf("[SELFTEST] TLS-IP rc=%d (%lu ms)\n", rc, millis() - t);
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

    // The TLS connection is established to the resolved Google IP. The HTTP
    // Host header selects the intended virtual host at the application layer.
    size_t n = ethTls.print("GET / HTTP/1.1\r\nHost: oauth2.googleapis.com\r\nConnection: close\r\n\r\n");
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
        Serial.printf("[SELFTEST] HTTPS response: %s\n", firstLine.c_str());
        Serial.println("[SELFTEST] PASS: W5500 TCP + TLS + HTTPS are working");
    } else {
        Serial.println("[SELFTEST] FAIL: TLS connected but no HTTPS response");
    }

    ethTls.stop();
    ethRaw.stop();
    Serial.println("[SELFTEST] ---- done ----");
}

// Heartbeat while auth is pending, so a stalled TLS connect is visible.
void logAuthWait() {
    static uint32_t lastBeat = 0;
    if (!firebaseStarted || app.ready() || millis() - lastBeat < 5000UL) return;
    lastBeat = millis();
    Serial.printf("[Firebase] Waiting for auth... queued tasks=%u tls=%s uplink=%s\n",
                  (unsigned)aClient.taskCount(),
                  uplinkClient.connected() ? "connected" : "not connected",
                  activeUplink());
}

void logMemory(const char *where) {
    Serial.printf("[MEM] %s: free=%u maxblock=%u loopstack_free=%u\n", where,
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap(),
                  (unsigned)uxTaskGetStackHighWaterMark(nullptr));
}

void startFirebaseIfReady() {
    if (firebaseStarted || !isOnline() || time(nullptr) < (time_t)MIN_VALID_EPOCH) return;

    logMemory("before auth");
    app.setTime(time(nullptr));
    initializeApp(aClient, app, getAuth(sa_auth), authDebugCallback, "authTask");
    app.getApp<Firestore::Documents>(Docs);
    firebaseStarted = true;
    Serial.println("[Firebase] Auth started");
}

// =========================================================================
//  LORA RX
// =========================================================================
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
            handlePacket(payload, radio.getRSSI(), radio.getSNR());
        } else {
            Serial.printf("[LoRa] readData failed (%d)\n", state);
        }
    } else {
        uint8_t junk[64];
        radio.readData(junk, min(len, (int)sizeof(junk)));
        Serial.printf("[LoRa] Ignored packet with unexpected length %d\n", len);
    }
    radio.startReceive();
}

// =========================================================================
//  PACKET HANDLING -> QUEUE
// =========================================================================
void handlePacket(const LoRaPayload &p, float rssi, float snr) {
    lastPacket.moisture[1] = p.sensor1_moisture;
    lastPacket.moisture[2] = p.sensor2_moisture;
    lastPacket.moisture[3] = p.sensor3_moisture;
    lastPacket.seq[1]      = p.sensor1_seq;
    lastPacket.seq[2]      = p.sensor2_seq;
    lastPacket.seq[3]      = p.sensor3_seq;
    lastPacket.rssi        = rssi;
    lastPacket.snr         = snr;
    lastPacket.receivedAt  = millis();
    lastPacket.valid       = true;

    Serial.printf("[LoRa] RX S1:%3d%% S2:%3d%% S3:%3d%% RSSI:%.1f SNR:%.1f\n",
                  p.sensor1_moisture, p.sensor2_moisture, p.sensor3_moisture,
                  rssi, snr);

    uint32_t rid = allocateRecordId();

    JsonDocument doc;
    doc["rid"]  = rid;
    doc["s1"]   = p.sensor1_moisture;
    doc["s2"]   = p.sensor2_moisture;
    doc["s3"]   = p.sensor3_moisture;
    doc["q1"]   = p.sensor1_seq;
    doc["q2"]   = p.sensor2_seq;
    doc["q3"]   = p.sensor3_seq;
    doc["rssi"] = rssi;
    doc["snr"]  = snr;
    doc["up"]   = millis();
    doc["ts"]   = isoTimestampNow();

    String line;
    serializeJson(doc, line);

    if (queueAppend(line)) {
        queuedCount++;
    } else {
        droppedCount++;
        Serial.printf("[QUEUE] Full or write failed - record r%u dropped (total dropped: %u)\n",
                      (unsigned)rid, (unsigned)droppedCount);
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

// =========================================================================
//  OFFLINE QUEUE - dispatch
//
//  Same append-only JSON-lines format as v1.1.0. The SD backend is used
//  whenever a card mounted; otherwise a small RAM ring keeps cloud writes
//  working (a missing card must not silently stop all uploads).
// =========================================================================
bool queueAppend(const String &line) {
    return sdReady ? sdQueueAppend(line) : ramQueueAppend(line);
}

bool queuePeekFirst(String &line, size_t &consumedBytes) {
    if (sdReady) return sdQueuePeekFirst(line, consumedBytes);
    consumedBytes = 0;
    return ramQueuePeekFirst(line);
}

void queueRemoveFirst(size_t consumedBytes) {
    if (sdReady) sdQueueRemoveFirst(consumedBytes);
    else         ramQueuePop();
}

uint32_t queueCountLines() {
    return sdReady ? sdQueueCountLines() : 0;
}

// =========================================================================
//  OFFLINE QUEUE - SD backend
//
//  Removal advances a byte offset (queueHead) instead of rewriting the file
//  for every delivered record. Rewriting a multi-hundred-KB file over a
//  shared 4 MHz bus per record would stall loop() for seconds - exactly
//  when a backlog is draining and LoRa is still arriving.
//
//  Durability rules (all ordering below is deliberate):
//   - Head offset is persisted to NVS every CHECKPOINT_EVERY_N deliveries.
//     A power cut therefore re-sends at most that many already-delivered
//     records; Firestore patches are idempotent, so this is harmless.
//   - Before any step that removes or replaces queue.jsonl, the persisted
//     head is zeroed FIRST. A stale offset applied to a new file would
//     silently skip good records.
//   - Compaction (reclaiming consumed space) uses write-tmp -> remove ->
//     rename. sdQueueRecover() finishes the job after a power cut:
//     "tmp present, queue missing" means tmp was fully written (it is
//     closed before the remove), so it is promoted.
// =========================================================================
bool sdQueueAppend(const String &line) {
    File f = SD.open(QUEUE_FILE, FILE_APPEND);
    if (!f) return false;

    if (f.size() > MAX_QUEUE_BYTES) {
        f.close();
        // Only compaction can free space, and only if something was consumed.
        if (queueHead == 0 || !sdQueueCompact()) return false;
        f = SD.open(QUEUE_FILE, FILE_APPEND);
        if (!f) return false;
    }

    size_t n = f.println(line);
    f.close();
    return n > 0;
}

bool sdQueuePeekFirst(String &line, size_t &consumedBytes) {
    if (!SD.exists(QUEUE_FILE)) return false;

    File f = SD.open(QUEUE_FILE, FILE_READ);
    if (!f) return false;

    bool found = false;
    if (f.seek(queueHead)) {
        while (f.available()) {
            line = f.readStringUntil('\n');
            consumedBytes = f.position();
            line.trim();
            if (line.length() > 0) { found = true; break; }
        }
    }
    f.close();

    if (!found) sdQueueReset();   // only blank lines / bad offset: start clean
    return found;
}

void sdQueueRemoveFirst(size_t consumedBytes) {
    queueHead = (uint32_t)consumedBytes;

    File f = SD.open(QUEUE_FILE, FILE_READ);
    size_t total = f ? f.size() : 0;
    if (f) f.close();

    if (queueHead >= total) {     // fully drained: cheapest possible removal
        sdQueueReset();
        return;
    }

    if (++deliveredSinceCkpt >= CHECKPOINT_EVERY_N) {
        prefs.putUInt("qhead", queueHead);
        deliveredSinceCkpt = 0;
    }
}

void sdQueueReset() {
    prefs.putUInt("qhead", 0);    // zero the offset BEFORE the file goes away
    SD.remove(QUEUE_FILE);
    queueHead = 0;
    deliveredSinceCkpt = 0;
}

bool sdQueueCompact() {
    File src = SD.open(QUEUE_FILE, FILE_READ);
    if (!src) return false;
    if (!src.seek(queueHead)) { src.close(); return false; }

    SD.remove(QUEUE_TMP_FILE);
    File tmp = SD.open(QUEUE_TMP_FILE, FILE_WRITE);
    if (!tmp) { src.close(); return false; }

    uint8_t buf[512];
    bool ok = true;
    while (src.available()) {
        int n = src.read(buf, sizeof(buf));
        if (n <= 0) break;
        if (tmp.write(buf, (size_t)n) != (size_t)n) { ok = false; break; }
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
        Serial.println("[QUEUE] Compaction rename failed - queue.tmp kept for recovery at next boot");
        return false;
    }

    queueHead = 0;
    deliveredSinceCkpt = 0;
    Serial.println("[QUEUE] Compacted");
    return true;
}

uint32_t sdQueueCountLines() {
    if (!SD.exists(QUEUE_FILE)) return 0;
    File f = SD.open(QUEUE_FILE, FILE_READ);
    if (!f) return 0;

    uint32_t n = 0;
    if (f.seek(queueHead)) {
        uint8_t buf[256];
        while (f.available()) {
            int r = f.read(buf, sizeof(buf));
            if (r <= 0) break;
            for (int i = 0; i < r; i++) if (buf[i] == '\n') n++;
        }
    }
    f.close();
    return n;
}

void sdQueueRecover() {
    bool haveQueue = SD.exists(QUEUE_FILE);
    bool haveTmp   = SD.exists(QUEUE_TMP_FILE);

    if (haveTmp) {
        if (!haveQueue) {
            if (SD.rename(QUEUE_TMP_FILE, QUEUE_FILE)) {
                haveQueue = true;
                Serial.println("[QUEUE] Recovered interrupted compaction");
            }
        } else {
            SD.remove(QUEUE_TMP_FILE);   // partial copy; the original is intact
        }
    }

    queueHead = prefs.getUInt("qhead", 0);
    if (!haveQueue) {
        if (queueHead != 0) prefs.putUInt("qhead", 0);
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

    if (queueHead > size) queueHead = 0;

    // A power cut mid-append can leave an unterminated last line; without a
    // newline the next record would be glued onto it and both would be lost.
    if (needsNewline) {
        File a = SD.open(QUEUE_FILE, FILE_APPEND);
        if (a) { a.print('\n'); a.close(); }
    }
}

// =========================================================================
//  OFFLINE QUEUE - RAM fallback (no SD card)
// =========================================================================
bool ramQueueAppend(const String &line) {
    if (ramCount >= RAM_QUEUE_SLOTS || line.length() >= RAM_LINE_MAX) return false;
    uint8_t idx = (ramHead + ramCount) % RAM_QUEUE_SLOTS;
    strlcpy(ramQueue[idx], line.c_str(), RAM_LINE_MAX);
    ramCount++;
    return true;
}

bool ramQueuePeekFirst(String &line) {
    if (ramCount == 0) return false;
    line = ramQueue[ramHead];
    return true;
}

void ramQueuePop() {
    if (ramCount == 0) return;
    ramHead = (ramHead + 1) % RAM_QUEUE_SLOTS;
    ramCount--;
}

// =========================================================================
//  FIRESTORE UPLINK
//
//  Every queued reading is written to the SAME document:
//      sensors/IRR-12345
//  using a PATCH with an explicit mask, so only these fields are touched:
//      sensor1_moisture, sensor2_moisture, sensor3_moisture, timestamp
//  Fields written by other devices (humidity, pump1_active, ...) are
//  preserved untouched.
// =========================================================================
void noteUplinkFailure() {
    // Link + lease do not prove the Internet is reachable. After a few
    // consecutive failures on ETH, prefer Wi-Fi for a while (if it is up).
    if (activeLink != UPLINK_ETH) return;
    if (++ethFailStreak >= ETH_FAIL_LIMIT) {
        ethFailStreak = 0;
        ethPenaltyUntil = millis() + ETH_PENALTY_MS;
        Serial.println("[UPLINK] Repeated failures over ETH - preferring Wi-Fi for 60 s");
    }
}

void serviceFirestoreTransportCleanup() {
    if (!firestoreCleanupPending || firestoreBusy) return;
    if (millis() - firestoreCleanupAt < 25UL) return;

    if (activeLink == UPLINK_ETH) {
        Serial.println("[Firestore] Closing completed ETH TLS socket");
        ethTls.stop();
        ethRaw.stop();
    }

    firestoreCleanupPending = false;
    firestoreCleanupAt = 0;
}

void tryFlushQueue() {
    if (firestoreCleanupPending) return;
    if (firestoreCooldownUntil != 0) {
        if ((int32_t)(firestoreCooldownUntil - millis()) > 0) return;
        firestoreCooldownUntil = 0;
    }

    if (firestoreBusy) {
        // Safety net only; FirebaseClient normally reports its own timeout.
        // The record stays queued, and bumping activeTaskId makes any late
        // callback for the abandoned task a no-op.
        if (millis() - firestoreSentAt > FIRESTORE_TASK_TIMEOUT_MS) {
            Serial.println("[Firestore] Task timed out - abandoning, record stays queued");
            firestoreBusy = false;
            activeTaskId++;
            noteUplinkFailure();
            firestoreCleanupPending = true;
            firestoreCleanupAt = millis();
            firestoreCooldownUntil = millis() + FLUSH_RETRY_MS;
        }
        return;
    }
    if (!isOnline()) return;
    if (!firebaseStarted || !app.ready()) return;
    if (queuedCount == 0) return;
    if (millis() - lastFlushAttempt < FLUSH_RETRY_MS) return;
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
        Serial.printf("[QUEUE] Corrupt line dropped: %s\n", err.c_str());
        queueRemoveFirst(consumed);
        if (queuedCount > 0) queuedCount--;
        return;
    }

    String ts = rec["ts"] | "";

    // ---- Build the Firestore document ----
    // 255 is the LoRa node's invalid/no-reading sentinel. Never publish it
    // as 255% moisture. Invalid fields are omitted from the update mask, so
    // their previous cloud values remain untouched.
    Document<Values::Value> doc;
    String maskFields;
    bool haveField = false;

    int s1 = rec["s1"] | 255;
    int s2 = rec["s2"] | 255;
    int s3 = rec["s3"] | 255;

    if (s1 != 255) {
        doc.add("sensor1_moisture", Values::Value(Values::IntegerValue(s1)));
        maskFields += "sensor1_moisture";
        haveField = true;
    }
    if (s2 != 255) {
        if (haveField) maskFields += ",";
        doc.add("sensor2_moisture", Values::Value(Values::IntegerValue(s2)));
        maskFields += "sensor2_moisture";
        haveField = true;
    }
    if (s3 != 255) {
        if (haveField) maskFields += ",";
        doc.add("sensor3_moisture", Values::Value(Values::IntegerValue(s3)));
        maskFields += "sensor3_moisture";
        haveField = true;
    }
    if (ts.length() > 0) {
        if (haveField) maskFields += ",";
        doc.add("timestamp", Values::Value(Values::TimestampValue(ts)));
        maskFields += "timestamp";
        haveField = true;
    }

    if (!haveField) {
        Serial.printf("[Firestore] r%u has no valid fields - removing from queue\n", (unsigned)rec["rid"]);
        queueRemoveFirst(consumed);
        if (queuedCount > 0) queuedCount--;
        return;
    }

    // ---- Update mask ----
    PatchDocumentOptions patchOptions{
        DocumentMask(maskFields),
        DocumentMask(),
        Precondition()
    };

    String documentPath = String(FIRESTORE_COLLECTION) + "/" + GATEWAY_DEVICE_ID;

    pendingConsumedBytes = consumed;
    activeTaskId++;
    firestoreSentAt = millis();
    firestoreBusy = true;

    // The task uid is a sequence number so a stale callback (from a task
    // abandoned during an uplink switch) can never remove the wrong record.
    Docs.patch(aClient,
               Firestore::Parent(FIREBASE_PROJECT_ID),
               documentPath,
               patchOptions,
               doc,
               firestoreCallback,
               String(activeTaskId));
}

void firestoreCallback(AsyncResult &aResult) {
    if (!aResult.isResult()) return;
    if ((uint32_t)aResult.uid().toInt() != activeTaskId) return;  // stale task
    if (!firestoreBusy) return;                                   // already settled

    bool delivered = false;

    if (aResult.isError()) {
        int code = aResult.error().code();
        Serial.printf("[Firestore] task=%s FAILED code=%d msg=%s\n",
                      aResult.uid().c_str(), code, aResult.error().message().c_str());
        // 404 means the doc doesn't exist yet - patch semantics here still
        // create it, so treat as delivered only if the message says so.
        // 409 is reserved for createDocument collisions (not used here).
        if (code == 409) delivered = true;
    } else if (aResult.available()) {
        Serial.printf("[Firestore] task=%s OK\n", aResult.uid().c_str());
        delivered = true;
    }

    if (delivered) {
        ethFailStreak = 0;
        queueRemoveFirst(pendingConsumedBytes);
        if (queuedCount > 0) queuedCount--;
        lastFlushAttempt = millis();
        firestoreCooldownUntil = millis() + FIRESTORE_TLS_COOLDOWN_MS;
    } else {
        noteUplinkFailure();
        lastFlushAttempt = millis();
        firestoreCooldownUntil = millis() + FLUSH_RETRY_MS;
    }

    // The callback can run while FirebaseClient is still unwinding the HTTP
    // response. Defer stop() until the next loop turn so BearSSL is not torn
    // down from inside its own callback.
    firestoreBusy = false;
    firestoreCleanupPending = true;
    firestoreCleanupAt = millis();
}

// =========================================================================
//  FIREBASE AUTH CALLBACK
//
//  Called by FirebaseClient whenever the ServiceAuth token is refreshed,
//  fails, or reports an error. We only need to log it; the library uses
//  app.ready() to gate Firestore writes, so no state machine is required.
// =========================================================================
void authDebugCallback(AsyncResult &aResult) {
    if (aResult.isEvent()) {
        Serial.printf("[Auth] event: %s (code %d)\n",
                      aResult.eventLog().message().c_str(), aResult.eventLog().code());
    }
    if (aResult.isDebug()) {
        Serial.printf("[Auth] debug: %s\n", aResult.debug().c_str());
    }
    if (!aResult.isResult()) return;

    if (aResult.isError()) {
        Serial.printf("[Auth] FAILED code=%d msg=%s\n",
                      aResult.error().code(),
                      aResult.error().message().c_str());
        logMemory("auth failure");
    } else if (aResult.available()) {
        Serial.printf("[Auth] Token refreshed OK\n");
    }
}

// =========================================================================
//  OLED
// =========================================================================
void updateDisplay() {
#if (SD_CS == OLED_RST)
    // SD chip-select and the panel's RESET are the same wire: every SD
    // transaction briefly holds the SSD1306 in reset, wiping its charge-pump
    // and display-on state. Re-running the init sequence once per frame
    // makes the panel self-heal within a second. Moving SD_CS to a free
    // header GPIO removes the need for this.
    display.initDisplay();
    display.setPowerSave(0);
#endif

    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    display.drawStr(0, 9, "Firestore GW v" FW_VERSION);
    display.drawHLine(0, 11, 128);

    int y = 21;
    for (int id = 1; id <= SENSOR_COUNT; id++) {
        char buf[32];
        snprintf(buf, sizeof(buf), "S%d:", id);
        display.drawStr(0, y, buf);

        if (lastPacket.valid) {
            snprintf(buf, sizeof(buf), "%3d%%", lastPacket.moisture[id]);
            display.drawStr(24, y, buf);
            snprintf(buf, sizeof(buf), "q:%u", lastPacket.seq[id]);
            display.drawStr(64, y, buf);
        } else {
            display.drawStr(24, y, "--%");
            display.drawStr(64, y, "q:--");
        }
        y += 10;
    }

    const char *linkName = (activeLink == UPLINK_ETH)  ? "ETH"
                         : (activeLink == UPLINK_WIFI) ? "WiFi"
                                                       : "--";
    bool fbOk = firebaseStarted && app.ready();

    char statusBuf[32];
    snprintf(statusBuf, sizeof(statusBuf), "Link:%-4s FB:%s", linkName, fbOk ? "OK" : "--");
    display.drawStr(0, y, statusBuf);
    y += 10;

    char queueBuf[32];
    snprintf(queueBuf, sizeof(queueBuf), "Q:%u D:%u %s",
             (unsigned)queuedCount, (unsigned)droppedCount, sdReady ? "SD" : "RAM");
    display.drawStr(0, y, queueBuf);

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
