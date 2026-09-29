/**
 * @file    Heltec_Firestore_Gateway.ino
 * @brief   LoRa -> Cloud Firestore bridge for Heltec WiFi LoRa 32 V4.3
 * @version 1.2.4
 *
 * Receives the 9-byte LoRaPayload broadcast by SENSOR_NODE_2.ino and
 * patches Cloud Firestore's sensors/IRR-12345 document with the latest
 * moisture readings. Ethernet is preferred, Wi-Fi is the fallback, and
 * an SD card provides the offline append-only queue.
 *
 * NOTE:
 * FirebaseClient's AsyncClientClass can switch Client objects, but the
 * ESP32 Core 3.x NetworkClientSecure is an lwIP socket TLS client and cannot
 * wrap Ethernet_Generic's W5500 EthernetClient. ESP_SSLClient is therefore
 * required for the Ethernet/Wi-Fi shared TLS transport.
 */

#include <Arduino.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <WiFi.h>
#include <SPI.h>
#include <SD.h>
#include <Preferences.h>
#include <time.h>
#include <Ethernet_Generic.h>
#include <ESP_SSLClient.h>

#define ENABLE_FIRESTORE
#define ENABLE_SERVICE_AUTH
#include <FirebaseClient.h>
#include <ArduinoJson.h>

#include "secret.h"

// =========================================================================
// CONFIGURATION
// =========================================================================
#define FW_VERSION          "1.2.4"
#define SERIAL_BAUD         115200

#define LORA_FREQ_MHZ       868.0
#define LORA_BW_KHZ         125.0
#define LORA_SF             12
#define LORA_CR             8
#define LORA_SYNC_WORD      0x12
#define LORA_POWER_DBM      14
#define LORA_PREAMBLE_LEN   8
#define LORA_TCXO_VOLTAGE   3.3

// Heltec WiFi LoRa 32 V4.3
#define LORA_NSS            8
#define LORA_SCK            9
#define LORA_MOSI           10
#define LORA_MISO           11
#define LORA_RST             12
#define LORA_BUSY            13
#define LORA_DIO1            14
#define FEM_EN               2
#define FEM_PA              46

#define OLED_SDA            17
#define OLED_SCL            18
#define VEXT_PIN            36

// W5500 + SD use the Arduino default SPI bus. LoRa uses a separate HSPI bus through RadioLib.
#define USER_SPI_SCK         5
#define USER_SPI_MOSI        6
#define USER_SPI_MISO        7
#define W5500_CS              4
#define W5500_RST             3
#define SD_CS                21

#define SENSOR_COUNT          3

#define DISPLAY_UPDATE_MS  1000UL
#define SENSOR_TIMEOUT_MS 30000UL
#define WIFI_RETRY_MS     10000UL
#define ETH_RETRY_MS       1000UL
#define ETH_DHCP_TIMEOUT_MS 50UL
#define ETH_DHCP_RESPONSE_MS 50UL
#define FLUSH_RETRY_MS     4000UL
#define NTP_RESYNC_MS      (6UL * 3600UL * 1000UL)
#define MAX_QUEUE_BYTES    200000UL
#define CHECKPOINT_EVERY_N 25

static const char *QUEUE_FILE     = "/queue.jsonl";
static const char *QUEUE_TMP_FILE = "/queue.tmp";

// Locally administered, unicast MAC address.
static const uint8_t ETHERNET_MAC[6] = {
    0x02, 0x47, 0x57, 0x47, 0x12, 0x30
};

// =========================================================================
// WIRE FORMAT - must match SENSOR_NODE_2.ino exactly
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
// GLOBALS - radio / display
// =========================================================================
// RadioLib uses this dedicated HSPI controller for the SX1262. Declaring it
// before the Module object is required because the Module constructor stores
// the SPIClass reference during global initialization.
SPIClass loraSPI(HSPI);

SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY, loraSPI);

// GPIO21 is also the verified SD CS. The V4.3 OLED reset is tied to VEXT,
// so U8X8_PIN_NONE avoids the conflict without consuming another GPIO.
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(
    U8G2_R0, U8X8_PIN_NONE, OLED_SCL, OLED_SDA);

volatile bool loraFlag = false;
void IRAM_ATTR onLoraDio1() {
    loraFlag = true;
}

struct LastPacketInfo {
    uint8_t  moisture[SENSOR_COUNT + 1];
    uint16_t seq[SENSOR_COUNT + 1];
    float    rssi;
    float    snr;
    uint32_t receivedAt;
    bool     valid;
} lastPacket = {};

// =========================================================================
// GLOBALS - shared SPI peripherals
// =========================================================================
// The Arduino default SPI object is reserved for W5500 + SD because
// Ethernet_Generic binds its controller to the global SPI instance.
// LoRa is isolated on HSPI through RadioLib above.
bool sdReady = false;
bool w5500Ready = false;

// =========================================================================
// GLOBALS - uplink / time
// =========================================================================
enum UplinkType : uint8_t {
    UPLINK_NONE,
    UPLINK_ETH,
    UPLINK_WIFI
};

UplinkType selectedUplink = UPLINK_NONE;
UplinkType firebaseUplink = UPLINK_NONE;

bool ethDhcpValid = false;
bool lastEthLinkUp = false;
uint32_t lastEthDhcpAttempt = 0;

uint32_t lastWifiAttempt = 0;
bool wasConnected = false;
bool wifiConnectStarted = false;
bool wifiRetryLogged = false;

bool ntpSynced = false;
uint32_t lastNtpSync = 0;
bool ntpStartPending = false;
bool firebaseInitialized = false;

// =========================================================================
// GLOBALS - Firebase / Firestore
//
// ESP_SSLClient is the common TLS layer. Its underlying Client is switched
// between WiFiClient and EthernetClient only after Firebase's async queue
// has been stopped, preventing a live task from changing transports.
// =========================================================================
ServiceAuth sa_auth(FIREBASE_CLIENT_EMAIL, FIREBASE_PROJECT_ID,
                    FIREBASE_PRIVATE_KEY, 3000);

FirebaseApp app;

WiFiClient wifiClient;
EthernetClient ethernetClient;
ESP_SSLClient ssl_client;

using AsyncClient = AsyncClientClass;
AsyncClient aClient(ssl_client);
Firestore::Documents Docs;

volatile bool firestoreBusy = false;
size_t pendingConsumedBytes = 0;

// =========================================================================
// GLOBALS - offline queue / NVS
// =========================================================================
Preferences prefs;
uint32_t nextRecordId = 1;
uint32_t recordsSinceCheckpt = 0;
uint32_t queuedCount = 0;
uint32_t droppedCount = 0;
uint32_t lastFlushAttempt = 0;
uint32_t lastDisplayUpdate = 0;

// =========================================================================
// GLOBALS - incremental SD queue compaction
// =========================================================================
enum QueueCompactState : uint8_t {
    QUEUE_COMPACT_IDLE,
    QUEUE_COMPACT_COPYING,
    QUEUE_COMPACT_COMMIT
};

QueueCompactState queueCompactState = QUEUE_COMPACT_IDLE;
File queueSrc;
File queueTmp;
size_t queueCompactRemaining = 0;

// =========================================================================
// PROTOTYPES
// =========================================================================
void setupPins();
void setupDisplay();
void setupLoRa();
void setupStorage();
void setupEthernet();
void setupFirebase();

void serviceWifi();
void serviceEthernet();
void serviceUplink();
void serviceFirebaseTransport();
void serviceNtp();

bool isOnline();
const char *activeUplink();
bool ethernetHasValidLease();

String isoTimestampNow();

void handlePacket(const LoRaPayload &p, float rssi, float snr);
uint32_t allocateRecordId();

bool queueAppend(const String &line);
bool queuePeekFirst(String &line, size_t &consumedBytes);
void queueRemoveFirst(size_t consumedBytes);
void serviceQueueCompaction();
uint32_t queueCountLines();

void tryFlushQueue();
void authDebugCallback(AsyncResult &aResult);
void firestoreCallback(AsyncResult &aResult);

void updateDisplay();
void handleError(const char *msg);

bool w5500Present();
void switchFirebaseTransport(UplinkType newUplink);

// =========================================================================
// SETUP
// =========================================================================
void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(1000);
    Serial.printf("\\n[BOOT] Heltec Firestore Gateway v%s\\n", FW_VERSION);

    setupPins();
    setupDisplay();
    setupLoRa();

    prefs.begin("gwstate", false);
    nextRecordId = prefs.getUInt("nextId", 1);
    Serial.printf("[NVS] Resuming record id counter at %u\\n", nextRecordId);

    // SD is initialized before W5500 because both devices share the default SPI bus.
    setupStorage();
    setupEthernet();

    // Give Ethernet the first opportunity immediately. This initializes the
    // W5500 DHCP stack before Wi-Fi is allowed to become the fallback uplink.
    serviceEthernet();

    // Start Wi-Fi once and let the ESP32 driver associate in the background.
    // Ethernet remains the preferred transport while Wi-Fi is only a fallback.
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    wifiConnectStarted = true;
    lastWifiAttempt = millis();
    Serial.println("[WiFi] Connection started (background).");

    // Firebase auth is started only after an uplink has an IP and NTP has
    // produced a valid clock. This avoids signing a JWT with epoch time.
    setupFirebase();

    // DHCP is serviced from loop(); do not assume Ethernet has an IP yet.
    selectedUplink = UPLINK_NONE;
    serviceUplink();

    Serial.printf("[BOOT] W5500 VERSIONR: %s\\n",
                  w5500Ready ? "0x04 OK" : "NOT DETECTED");

    if (sdReady) {
        Serial.printf("[BOOT] SD queue resumed: %u record(s)\\n",
                      queuedCount);
    } else {
        Serial.println("[BOOT] SD queue disabled");
    }

    Serial.printf("[BOOT] Active uplink: %s\\n", activeUplink());

    if (selectedUplink == UPLINK_ETH) {
        Serial.printf("[BOOT] IP: %s\\n",
                      Ethernet.localIP().toString().c_str());
    } else if (selectedUplink == UPLINK_WIFI) {
        Serial.printf("[BOOT] IP: %s\\n",
                      WiFi.localIP().toString().c_str());
    }

    updateDisplay();
    Serial.println("[READY] Gateway initialized.");
}

// =========================================================================
// LOOP - cooperative application processing
// =========================================================================
void loop() {
    serviceEthernet();
    serviceWifi();
    serviceUplink();

    serviceFirebaseTransport();

    time_t nowSec = time(nullptr);
    if (nowSec > 100000) {
        app.setTime(nowSec);
        ntpSynced = true;
        ntpStartPending = false;
    }

    serviceNtp();

    // ---- LoRa RX ----
    if (loraFlag) {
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
                Serial.printf("[LoRa] readData failed (%d)\\n", state);
            }
        } else {
            uint8_t junk[64];
            radio.readData(junk, min(len, (int)sizeof(junk)));
            Serial.printf("[LoRa] Ignored packet with unexpected length %d\\n",
                          len);
        }

        radio.startReceive();
    }

    // SD compaction is intentionally sliced to one 256-byte transfer per
    // iteration so a large queue cannot monopolize the LoRa service loop.
    serviceQueueCompaction();
    tryFlushQueue();

    if (lastPacket.valid &&
        millis() - lastPacket.receivedAt > SENSOR_TIMEOUT_MS) {
        lastPacket.valid = false;
    }

    if (millis() - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
        updateDisplay();
        lastDisplayUpdate = millis();
    }

    yield();
}

// =========================================================================
// HARDWARE SETUP
// =========================================================================
void setupPins() {
    pinMode(VEXT_PIN, OUTPUT);
    digitalWrite(VEXT_PIN, LOW);
    delay(10);

    // Keep the existing V4.3 FEM handling unchanged.
    pinMode(FEM_EN, OUTPUT);
    digitalWrite(FEM_EN, LOW);
    pinMode(FEM_PA, OUTPUT);
    digitalWrite(FEM_PA, LOW);

    pinMode(W5500_RST, OUTPUT);
    digitalWrite(W5500_RST, HIGH);

    pinMode(W5500_CS, OUTPUT);
    digitalWrite(W5500_CS, HIGH);

    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);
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
    // RadioLib is explicitly bound to HSPI, leaving the Arduino default
    // SPI controller free for Ethernet_Generic and SD. This avoids changing
    // the global SPI pin routing behind either driver's back.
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
        Serial.printf("FAILED (%d)\\n", state);
        handleError("LoRa Init Failed");
        while (1) delay(1000);
    }

    radio.setDio2AsRfSwitch(true);
    radio.setCRC(true);
    radio.setDio1Action(onLoraDio1);

    state = radio.startReceive();

    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] startReceive FAILED (%d)\\n", state);
        handleError("LoRa RX Start Failed");
        while (1) delay(1000);
    }

    Serial.println("OK");
    Serial.printf("[LoRa] Listening on %.1f MHz SF%d BW%.0f kHz\\n",
                  LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ);
}

void setupStorage() {
    // Mount at 4 MHz first, exactly as the verified hardware test does.
    // Ethernet_Generic uses the Arduino default SPI object, so SD must
    // share that same controller. The verified hardware test uses this exact
    // arrangement and mounts SD at 4 MHz before Ethernet starts.
    SPI.begin(USER_SPI_SCK, USER_SPI_MISO, USER_SPI_MOSI);

    if (!SD.begin(SD_CS, SPI, 4000000)) {
        Serial.println("[SD] Mount failed - offline queue disabled.");
        sdReady = false;
        return;
    }

    sdReady = true;

    uint8_t type = SD.cardType();
    uint64_t sizeMB = SD.cardSize() / (1024ULL * 1024ULL);

    Serial.printf("[SD] Type=%u Size=%llu MB\\n",
                  type, (unsigned long long)sizeMB);

    // A leftover temporary file is never treated as committed queue data.
    if (SD.exists(QUEUE_TMP_FILE)) {
        SD.remove(QUEUE_TMP_FILE);
    }

    queuedCount = queueCountLines();
    Serial.printf("[QUEUE] %u record(s) pending from previous session\\n",
                  queuedCount);
}

void setupEthernet() {
    // Exact reset sequence from the verified W5500 + SD test.
    digitalWrite(W5500_RST, LOW);
    delay(10);
    digitalWrite(W5500_RST, HIGH);
    delay(250);

    Ethernet.init(W5500_CS);

    w5500Ready = w5500Present();

    Serial.printf("[W5500] VERSIONR %s\\n",
                  w5500Ready ? "0x04 OK" : "FAIL");

    if (!w5500Ready) {
        Serial.println("[ETH] Hardware not detected - Ethernet disabled.");
    } else {
        Serial.println("[ETH] Ready; DHCP will be retried non-fatally.");
    }
}

void setupFirebase() {
    // Preserve the original sketch's TLS behavior. setInsecure() is not
    // certificate validation and should be replaced with a CA trust store
    // for a deployment where server identity must be cryptographically
    // validated.
    ssl_client.setInsecure();
    ssl_client.setBufferSizes(2048, 1024);
}

// =========================================================================
// W5500 / ETHERNET
// =========================================================================
bool w5500Present() {
    SPI.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE0));

    digitalWrite(W5500_CS, LOW);

    SPI.transfer(0x00);
    SPI.transfer(0x39);
    SPI.transfer(0x00);

    uint8_t version = SPI.transfer(0x00);

    digitalWrite(W5500_CS, HIGH);
    SPI.endTransaction();

    return version == 0x04;
}

bool ethernetHasValidLease() {
    if (!w5500Ready) return false;
    if (Ethernet.linkStatus() != LinkON) return false;
    if (!ethDhcpValid) return false;

    IPAddress ip = Ethernet.localIP();
    IPAddress dns = Ethernet.dnsServerIP();

    return ip != IPAddress(0, 0, 0, 0) &&
           dns != IPAddress(0, 0, 0, 0);
}

void serviceEthernet() {
    if (!w5500Ready) return;

    // Do not gate DHCP on linkStatus(). With W5500/Ethernet_Generic the PHY
    // status can remain Unknown until Ethernet.begin() initializes the stack.
    // Gating DHCP on LinkON would therefore create a circular dependency.
    const auto linkState = Ethernet.linkStatus();
    const bool linkUp = (linkState == LinkON);

    if (linkState != LinkON && linkState != LinkOFF) {
        // Unknown is diagnostic only. It must not prevent DHCP from running.
        if (lastEthLinkUp) {
            lastEthLinkUp = false;
            Serial.println("[ETH] Link status UNKNOWN; DHCP still active.");
        }
    } else if (linkUp != lastEthLinkUp) {
        lastEthLinkUp = linkUp;

        Serial.printf("[ETH] Link %s\n",
                      linkUp ? "UP" : "DOWN");

        if (!linkUp) {
            ethDhcpValid = false;
        }
    }

    if (!ethDhcpValid &&
        (lastEthDhcpAttempt == 0 ||
         millis() - lastEthDhcpAttempt >= ETH_RETRY_MS)) {

        lastEthDhcpAttempt = millis();

        // Ethernet_Generic's DHCP call is synchronous, so use a deliberately
        // short timeout. This call is made even when PHY status is Unknown,
        // allowing the W5500 stack to initialize and expose its real link state.
        int result = Ethernet.begin(
            const_cast<uint8_t *>(ETHERNET_MAC),
            ETH_DHCP_TIMEOUT_MS,
            ETH_DHCP_RESPONSE_MS);

        if (result == 1) {
            IPAddress ip = Ethernet.localIP();
            IPAddress dns = Ethernet.dnsServerIP();

            if (ip != IPAddress(0, 0, 0, 0) &&
                dns != IPAddress(0, 0, 0, 0)) {

                ethDhcpValid = true;

                Serial.printf("[ETH] DHCP lease acquired, IP=%s DNS=%s\n",
                              ip.toString().c_str(),
                              dns.toString().c_str());

                configTime(0, 0, "pool.ntp.org", "time.nist.gov");
                lastNtpSync = millis();
                ntpStartPending = true;
            }
        }
    }

    if (ethDhcpValid) {
        // A definite PHY-down indication immediately removes Ethernet from
        // the preferred-uplink decision. Unknown is not treated as down.
        if (Ethernet.linkStatus() == LinkOFF) {
            ethDhcpValid = false;
            Serial.println("[ETH] Link DOWN; Ethernet lease invalidated.");
            return;
        }

        Ethernet.maintain();

        if (!ethernetHasValidLease()) {
            ethDhcpValid = false;
            Serial.println("[ETH] DHCP lease no longer valid.");
        }
    }
}

// =========================================================================
// UPLINK STATE MACHINE
// =========================================================================
void serviceWifi() {
    const wl_status_t status = WiFi.status();

    if (status == WL_CONNECTED) {
        if (!wasConnected) {
            wasConnected = true;
            wifiRetryLogged = false;

            Serial.printf("[WiFi] Connected, IP=%s\\n",
                          WiFi.localIP().toString().c_str());

            configTime(0, 0, "pool.ntp.org", "time.nist.gov");
            lastNtpSync = millis();
            ntpStartPending = true;
        }

        return;
    }

    if (wasConnected) {
        wasConnected = false;
        wifiConnectStarted = false;
        Serial.println("[WiFi] Connection lost - fallback available.");
    }

    // Never disconnect/reconnect on every pass through loop(). The ESP32
    // driver already performs association asynchronously. A new begin() is
    // issued only after the retry interval, and the retry is logged once.
    if (!wifiConnectStarted) {
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        wifiConnectStarted = true;
        lastWifiAttempt = millis();
        wifiRetryLogged = false;
        Serial.println("[WiFi] Connection attempt started.");
        return;
    }

    if (millis() - lastWifiAttempt >= WIFI_RETRY_MS) {
        lastWifiAttempt = millis();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

        if (!wifiRetryLogged) {
            Serial.println("[WiFi] Background retry enabled.");
            wifiRetryLogged = true;
        }
    }
}

void serviceUplink() {
    UplinkType wanted = UPLINK_NONE;

    // Wired first, Wi-Fi only if Ethernet lacks both link and a valid lease.
    if (ethernetHasValidLease()) {
        wanted = UPLINK_ETH;
    } else if (WiFi.status() == WL_CONNECTED) {
        wanted = UPLINK_WIFI;
    }

    if (wanted != selectedUplink) {
        selectedUplink = wanted;

        Serial.printf("[UPLINK] Preferred transport: %s\\n",
                      activeUplink());
    }

    // Retry the Firebase hand-off until the old async queue is actually
    // empty. This is important when an uplink changes during an auth task.
    if (firebaseUplink != selectedUplink) {
        switchFirebaseTransport(selectedUplink);
    }
}

bool isOnline() {
    return selectedUplink != UPLINK_NONE;
}

const char *activeUplink() {
    switch (selectedUplink) {
        case UPLINK_ETH:
            return "ETH";

        case UPLINK_WIFI:
            return "WIFI";

        default:
            return "--";
    }
}

void switchFirebaseTransport(UplinkType newUplink) {
    if (newUplink == UPLINK_NONE) {
        if (firebaseInitialized) {
            if (aClient.taskCount() != 0) {
                aClient.stopAsync(true);
                return;
            }
            ssl_client.stop();
        }
        firebaseUplink = UPLINK_NONE;
        return;
    }

    // Service-account JWTs require a valid wall clock. NTP is asynchronous,
    // so defer Firebase startup until time(nullptr) is valid.
    if (time(nullptr) < 100000) return;

    if (firebaseInitialized && firebaseUplink != newUplink) {
        // Never swap the underlying Client while Firebase has active tasks.
        if (aClient.taskCount() != 0) {
            aClient.stopAsync(true);
            return;
        }
        ssl_client.stop();
    }

    if (newUplink == UPLINK_ETH) {
        ssl_client.setClient(&ethernetClient);
    } else {
        ssl_client.setClient(&wifiClient);
    }

    firebaseUplink = newUplink;

    if (!firebaseInitialized) {
        initializeApp(aClient, app, getAuth(sa_auth),
                      authDebugCallback, "authTask");
        app.getApp<Firestore::Documents>(Docs);
        firebaseInitialized = true;
    }

    Serial.printf("[Firebase] Transport switched to %s\n", activeUplink());
}

void serviceFirebaseTransport() {
    // During a transport change, app.loop() must continue running so
    // stopAsync(true) can retire the old tasks. Once the queue is empty,
    // serviceUplink() performs the actual Client switch.
    if (firebaseInitialized &&
        (aClient.taskCount() != 0 || firebaseUplink == selectedUplink)) {
        app.loop();
    }
}

// =========================================================================
// TIME
// =========================================================================
void serviceNtp() {
    if (!isOnline()) return;

    if (time(nullptr) > 100000) {
        if (!ntpSynced) {
            Serial.println("[NTP] Time synchronized.");
        }
        ntpSynced = true;
        ntpStartPending = false;
        app.setTime(time(nullptr));
        serviceUplink();
    }

    if (!ntpSynced && ntpStartPending) {
        return;
    }

    if (millis() - lastNtpSync >= NTP_RESYNC_MS) {
        configTime(0, 0, "pool.ntp.org", "time.nist.gov");
        lastNtpSync = millis();
        ntpStartPending = true;
    }
}

String isoTimestampNow() {
    time_t now = time(nullptr);

    if (now < 100000) return "";

    struct tm tmInfo;
    gmtime_r(&now, &tmInfo);

    char buf[25];
    strftime(buf, sizeof(buf),
             "%Y-%m-%dT%H:%M:%SZ", &tmInfo);

    return String(buf);
}

// =========================================================================
// PACKET HANDLING -> SD QUEUE
// =========================================================================
void handlePacket(const LoRaPayload &p, float rssi, float snr) {
    lastPacket.moisture[1] = p.sensor1_moisture;
    lastPacket.moisture[2] = p.sensor2_moisture;
    lastPacket.moisture[3] = p.sensor3_moisture;

    lastPacket.seq[1] = p.sensor1_seq;
    lastPacket.seq[2] = p.sensor2_seq;
    lastPacket.seq[3] = p.sensor3_seq;

    lastPacket.rssi = rssi;
    lastPacket.snr = snr;
    lastPacket.receivedAt = millis();
    lastPacket.valid = true;

    Serial.printf(
        "[LoRa] RX S1:%3d%% S2:%3d%% S3:%3d%% RSSI:%.1f SNR:%.1f\\n",
        p.sensor1_moisture,
        p.sensor2_moisture,
        p.sensor3_moisture,
        rssi,
        snr);

    uint32_t rid = allocateRecordId();

    JsonDocument doc;

    doc["rid"] = rid;
    doc["s1"] = p.sensor1_moisture;
    doc["s2"] = p.sensor2_moisture;
    doc["s3"] = p.sensor3_moisture;
    doc["q1"] = p.sensor1_seq;
    doc["q2"] = p.sensor2_seq;
    doc["q3"] = p.sensor3_seq;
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
            "[QUEUE] Full/write failed - record r%u dropped (total %u)\\n",
            rid,
            droppedCount);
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
// OFFLINE QUEUE - SD JSONL
//
// Removal remains atomic at the file level: the first line is read first,
// the remaining bytes are copied to queue.tmp, and only a successful rename
// replaces queue.jsonl. The copy is sliced across loop iterations so the
// LoRa receive path is not held inside a large while() file-copy loop.
// =========================================================================
bool queueAppend(const String &line) {
    if (!sdReady) return false;

    File existing = SD.open(QUEUE_FILE, FILE_APPEND);

    if (!existing) return false;

    if (existing.size() + line.length() + 1 > MAX_QUEUE_BYTES) {
        existing.close();
        return false;
    }

    bool ok = existing.println(line);
    existing.close();

    return ok;
}

bool queuePeekFirst(String &line, size_t &consumedBytes) {
    if (!sdReady || !SD.exists(QUEUE_FILE)) return false;

    File f = SD.open(QUEUE_FILE, FILE_READ);

    if (!f || f.size() == 0) {
        if (f) f.close();
        return false;
    }

    line = f.readStringUntil('\\n');
    consumedBytes = f.position();

    f.close();

    line.trim();

    return line.length() > 0;
}

void queueRemoveFirst(size_t consumedBytes) {
    if (!sdReady) return;
    if (queueCompactState != QUEUE_COMPACT_IDLE) return;

    File src = SD.open(QUEUE_FILE, FILE_READ);

    if (!src) return;

    size_t total = src.size();

    if (consumedBytes >= total) {
        src.close();
        SD.remove(QUEUE_FILE);
        return;
    }

    if (!src.seek(consumedBytes)) {
        src.close();
        return;
    }

    File tmp = SD.open(QUEUE_TMP_FILE, FILE_WRITE);

    if (!tmp) {
        src.close();
        return;
    }

    queueSrc = src;
    queueTmp = tmp;
    queueCompactRemaining = total - consumedBytes;
    queueCompactState = QUEUE_COMPACT_COPYING;
}

void serviceQueueCompaction() {
    if (queueCompactState == QUEUE_COMPACT_IDLE) return;

    if (queueCompactState == QUEUE_COMPACT_COPYING) {
        uint8_t buf[256];

        size_t n = min(queueCompactRemaining, sizeof(buf));

        if (n == 0) {
            queueSrc.close();
            queueTmp.close();
            queueCompactState = QUEUE_COMPACT_COMMIT;
            return;
        }

        size_t readCount = queueSrc.read(buf, n);

        if (readCount == 0) {
            queueSrc.close();
            queueTmp.close();
            SD.remove(QUEUE_TMP_FILE);

            queueCompactState = QUEUE_COMPACT_IDLE;
            firestoreBusy = false;
            return;
        }

        size_t written = queueTmp.write(buf, readCount);

        if (written != readCount) {
            queueSrc.close();
            queueTmp.close();
            SD.remove(QUEUE_TMP_FILE);

            queueCompactState = QUEUE_COMPACT_IDLE;
            firestoreBusy = false;
            return;
        }

        queueCompactRemaining -= readCount;
        return;
    }

    if (queueCompactState == QUEUE_COMPACT_COMMIT) {
        queueSrc.close();
        queueTmp.close();

        if (!SD.remove(QUEUE_FILE)) {
            Serial.println("[QUEUE] Could not remove old queue file.");
            SD.remove(QUEUE_TMP_FILE);
        } else if (!SD.rename(QUEUE_TMP_FILE, QUEUE_FILE)) {
            Serial.println(
                "[QUEUE] Atomic rename failed; queue data remains in tmp.");
        } else {
            if (queuedCount > 0) queuedCount--;
        }

        queueCompactState = QUEUE_COMPACT_IDLE;
        firestoreBusy = false;
    }
}

uint32_t queueCountLines() {
    if (!sdReady || !SD.exists(QUEUE_FILE)) return 0;

    File f = SD.open(QUEUE_FILE, FILE_READ);

    if (!f) return 0;

    uint32_t n = 0;

    while (f.available()) {
        f.readStringUntil('\\n');
        ++n;
    }

    f.close();

    return n;
}

// =========================================================================
// FIRESTORE UPLINK
//
// Every record patches the same document:
//
//     sensors/IRR-12345
//
// The explicit document mask means only these fields are changed:
//   sensor1_moisture
//   sensor2_moisture
//   sensor3_moisture
//   timestamp
//
// All other Firestore fields remain untouched.
// =========================================================================
void tryFlushQueue() {
    if (firestoreBusy) return;
    if (!sdReady) return;
    if (!isOnline()) return;
    if (firebaseUplink != selectedUplink) return;
    if (!app.ready()) return;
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
        Serial.printf("[QUEUE] Corrupt line dropped: %s\\n",
                      err.c_str());

        queueRemoveFirst(consumed);

        if (queueCompactState != QUEUE_COMPACT_IDLE) {
            firestoreBusy = true;
        }

        return;
    }

    String ts = rec["ts"] | "";

    Document<Values::Value> doc;

    doc.add(
        "sensor1_moisture",
        Values::Value(
            Values::IntegerValue((int)rec["s1"])));

    doc.add(
        "sensor2_moisture",
        Values::Value(
            Values::IntegerValue((int)rec["s2"])));

    doc.add(
        "sensor3_moisture",
        Values::Value(
            Values::IntegerValue((int)rec["s3"])));

    String maskFields =
        "sensor1_moisture,"
        "sensor2_moisture,"
        "sensor3_moisture";

    if (ts.length() > 0) {
        doc.add(
            "timestamp",
            Values::Value(
                Values::TimestampValue(ts)));

        maskFields += ",timestamp";
    }

    PatchDocumentOptions patchOptions{
        DocumentMask(maskFields),
        DocumentMask(),
        Precondition()
    };

    String documentPath =
        String(FIRESTORE_COLLECTION) +
        "/" +
        GATEWAY_DEVICE_ID;

    pendingConsumedBytes = consumed;
    firestoreBusy = true;

    Docs.patch(
        aClient,
        Firestore::Parent(FIREBASE_PROJECT_ID),
        documentPath,
        patchOptions,
        doc,
        firestoreCallback,
        GATEWAY_DEVICE_ID);
}

void firestoreCallback(AsyncResult &aResult) {
    if (!aResult.isResult()) return;

    bool delivered = false;

    if (aResult.isError()) {
        Serial.printf(
            "[Firestore] task=%s FAILED code=%d msg=%s\\n",
            aResult.uid().c_str(),
            aResult.error().code(),
            aResult.error().message().c_str());

        // Preserve the original sketch's handling of the special
        // create/collision status.
        if (aResult.error().code() == 409) {
            delivered = true;
        }
    } else if (aResult.available()) {
        Serial.printf(
            "[Firestore] task=%s OK\\n",
            aResult.uid().c_str());

        delivered = true;
    }

    if (delivered) {
        queueRemoveFirst(pendingConsumedBytes);

        if (queueCompactState == QUEUE_COMPACT_IDLE) {
            firestoreBusy = false;
        } else {
            // Hold the queue lock until tmp has replaced the original file.
            firestoreBusy = true;
        }
    } else {
        firestoreBusy = false;
    }
}

// =========================================================================
// FIREBASE AUTH CALLBACK
// =========================================================================
void authDebugCallback(AsyncResult &aResult) {
    if (!aResult.isResult()) return;

    if (aResult.isError()) {
        Serial.printf(
            "[Auth] FAILED code=%d msg=%s\\n",
            aResult.error().code(),
            aResult.error().message().c_str());
    } else if (aResult.available()) {
        Serial.println("[Auth] Token refreshed OK");
    }
}

// =========================================================================
// OLED
// =========================================================================
void updateDisplay() {
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    display.drawStr(
        0, 10,
        "Firestore GW v" FW_VERSION);

    display.drawHLine(0, 12, 128);

    int y = 23;

    for (int id = 1; id <= SENSOR_COUNT; ++id) {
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
        } else {
            display.drawStr(24, y, "--%");
            display.drawStr(64, y, "q:--");
        }

        y += 11;
    }

    char statusBuf[32];

    snprintf(
        statusBuf,
        sizeof(statusBuf),
        "%s FB:%s",
        activeUplink(),
        app.ready() ? "OK" : "--");

    display.drawStr(0, y, statusBuf);
    y += 11;

    char queueBuf[32];

    snprintf(
        queueBuf,
        sizeof(queueBuf),
        "Queue:%-4u Drop:%u",
        queuedCount,
        droppedCount);

    display.drawStr(0, y, queueBuf);

    display.sendBuffer();
}

void handleError(const char *msg) {
    Serial.printf("[ERROR] %s\\n", msg);

    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 20, "ERROR");
    display.drawStr(0, 34, msg);
    display.sendBuffer();
}
