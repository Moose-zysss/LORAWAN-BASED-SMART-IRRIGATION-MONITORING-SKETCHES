/**
 * @file    Heltec_Firestore_Gateway.ino
 * @brief   LoRa -> Cloud Firestore bridge for Heltec WiFi LoRa 32 V4.3
 * @version 1.1.0
 *
 * Receives the 9-byte LoRaPayload broadcast by SENSOR_NODE_2.ino and
 * patches Cloud Firestore's sensors/IRR-12345 document with the latest
 * moisture readings. Queues readings to SPIFFS whenever Wi-Fi or
 * Firestore is unavailable and replays them once back online. Status is
 * shown on the built-in SSD1306 OLED. Nothing in loop() blocks.
 *
 * ------------------------------------------------------------------
 * REQUIRED secret.h CONTENT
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
 * The Firestore write is an explicit patch with a document mask, so the
 * fields owned by other devices (humidity, pump1_active, pump2_active,
 * pump3_active) are NEVER touched by this sketch.
 */

#include <Arduino.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <SPIFFS.h>
#include <Preferences.h>
#include <time.h>

// FirebaseClient (mobizt) feature flags - MUST precede the include.
#define ENABLE_FIRESTORE
#define ENABLE_SERVICE_AUTH
#include <FirebaseClient.h>

#include <ArduinoJson.h>

#include "secret.h"

// =========================================================================
//  CONFIGURATION
// =========================================================================
#define FW_VERSION          "1.1.0"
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
#define OLED_RST            21
#define VEXT_PIN            36

#define SENSOR_COUNT        3
#define INVALID_MOISTURE    0xFF

#define DISPLAY_UPDATE_MS   1000UL
#define SENSOR_TIMEOUT_MS   30000UL
#define WIFI_RETRY_MS       10000UL
#define FLUSH_RETRY_MS      4000UL
#define NTP_RESYNC_MS       (6UL * 3600UL * 1000UL)
#define MAX_QUEUE_BYTES     200000UL
#define CHECKPOINT_EVERY_N  25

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
//  GLOBALS - radio / display
// =========================================================================
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, OLED_RST, OLED_SCL, OLED_SDA);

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
//  GLOBALS - Wi-Fi / time
// =========================================================================
uint32_t lastWifiAttempt = 0;
bool     wasConnected    = false;
bool     ntpSynced       = false;
uint32_t lastNtpSync     = 0;

// =========================================================================
//  GLOBALS - Firebase / Firestore  (mobizt FirebaseClient 2.x)
// =========================================================================
ServiceAuth        sa_auth(FIREBASE_CLIENT_EMAIL, FIREBASE_PROJECT_ID,
                            FIREBASE_PRIVATE_KEY, 3000);
FirebaseApp        app;
WiFiClientSecure   ssl_client;
using AsyncClient = AsyncClientClass;
AsyncClient        aClient(ssl_client);
Firestore::Documents Docs;

volatile bool firestoreBusy          = false;
size_t        pendingConsumedBytes   = 0;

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

// =========================================================================
//  PROTOTYPES
// =========================================================================
void setupPins();
void setupDisplay();
void setupLoRa();
void serviceWifi();
void syncTimeBlocking(uint32_t timeoutMs);
String isoTimestampNow();
void handlePacket(const LoRaPayload &p, float rssi, float snr);
uint32_t allocateRecordId();
bool queueAppend(const String &line);
bool queuePeekFirst(String &line, size_t &consumedBytes);
void queueRemoveFirst(size_t consumedBytes);
uint32_t queueCountLines();
void tryFlushQueue();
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

    // ---- offline queue + record-id counter ----
    prefs.begin("gwstate", false);
    nextRecordId = prefs.getUInt("nextId", 1);
    Serial.printf("[NVS] Resuming record id counter at %u\n", nextRecordId);

    if (!SPIFFS.begin(true)) {
        Serial.println("[SPIFFS] Mount failed even after format - offline queue disabled!");
    } else {
        queuedCount = queueCountLines();
        Serial.printf("[QUEUE] %u record(s) pending from a previous session\n", queuedCount);
    }

    // ---- Wi-Fi: bounded one-time wait; ongoing reconnects are non-blocking ----
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("[WiFi] Connecting");
    uint32_t wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 20000UL) {
        Serial.print(".");
        delay(250);
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        wasConnected = true;
        Serial.printf("[WiFi] Connected, IP=%s\n", WiFi.localIP().toString().c_str());
        // Blocking NTP sync so the FIRST JWT has a valid iat and exp.
        // Without this, FirebaseClient signs with time=0 and Google
        // rejects every token with code=-119.
        syncTimeBlocking(15000);
    } else {
        Serial.println("[WiFi] Not connected yet - will keep retrying in loop().");
        Serial.println("[WiFi] Readings will be queued to flash until then.");
    }

    // ---- Firebase / Firestore ----
    ssl_client.setInsecure();
    initializeApp(aClient, app, getAuth(sa_auth), authDebugCallback, "authTask");
    app.getApp<Firestore::Documents>(Docs);

    updateDisplay();
    Serial.println("[READY] Gateway initialized.");
}

// =========================================================================
//  LOOP  (non-blocking)
// =========================================================================
void loop() {
    app.loop(); // pumps Firebase auth + async Firestore tasks

    // Keep FirebaseClient's JWT signer fed with the current wall clock.
    // Cheap to call, and it recovers automatically after the NTP resync
    // window or any Wi-Fi drop.
    time_t nowSec = time(nullptr);
    if (nowSec > 100000) app.setTime(nowSec);

    serviceWifi();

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
                Serial.printf("[LoRa] readData failed (%d)\n", state);
            }
        } else {
            uint8_t junk[64];
            radio.readData(junk, min(len, (int)sizeof(junk)));
            Serial.printf("[LoRa] Ignored packet with unexpected length %d\n", len);
        }
        radio.startReceive();
    }

    // ---- periodic NTP resync ----
    if (WiFi.status() == WL_CONNECTED && millis() - lastNtpSync > NTP_RESYNC_MS) {
        configTime(0, 0, "pool.ntp.org", "time.nist.gov");
        lastNtpSync = millis();
    }

    tryFlushQueue();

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
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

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

// =========================================================================
//  WI-FI  (non-blocking reconnect state machine)
// =========================================================================
void serviceWifi() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!wasConnected) {
            wasConnected = true;
            Serial.printf("[WiFi] Connected, IP=%s\n", WiFi.localIP().toString().c_str());
            if (!ntpSynced) {
                // Kick off SNTP; the resulting time will be picked up by
                // loop()'s app.setTime() as soon as the clock is valid.
                // Deliberately NOT calling app.setTime() here.
                configTime(0, 0, "pool.ntp.org", "time.nist.gov");
                lastNtpSync = millis();
            }
        }
        return;
    }

    if (wasConnected) {
        wasConnected = false;
        Serial.println("[WiFi] Connection lost - will retry.");
    }

    if (millis() - lastWifiAttempt >= WIFI_RETRY_MS) {
        lastWifiAttempt = millis();
        Serial.println("[WiFi] Retrying connection...");
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

void syncTimeBlocking(uint32_t timeoutMs) {
    Serial.print("[NTP] Syncing time");
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");
    uint32_t start = millis();
    while (time(nullptr) < 100000 && millis() - start < timeoutMs) {
        Serial.print(".");
        delay(200);
    }
    Serial.println();
    ntpSynced = time(nullptr) >= 100000;
    lastNtpSync = millis();

    if (ntpSynced) {
        app.setTime(time(nullptr));
        Serial.println("[NTP] Synced");
    } else {
        Serial.println("[NTP] Timed out - will retry later");
    }
}

String isoTimestampNow() {
    time_t now = time(nullptr);
    if (now < 100000) return "";
    struct tm tmInfo;
    gmtime_r(&now, &tmInfo);
    char buf[25];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tmInfo);
    return String(buf);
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
        Serial.printf("[QUEUE] Full or write failed - record r%d dropped (total dropped: %u)\n",
                      rid, droppedCount);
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
//  OFFLINE QUEUE (SPIFFS, append-only JSON-lines file)
// =========================================================================
bool queueAppend(const String &line) {
    File existing = SPIFFS.open(QUEUE_FILE, FILE_APPEND);
    if (!existing) return false;

    if (existing.size() > MAX_QUEUE_BYTES) {
        existing.close();
        return false;
    }

    existing.println(line);
    existing.close();
    return true;
}

bool queuePeekFirst(String &line, size_t &consumedBytes) {
    if (!SPIFFS.exists(QUEUE_FILE)) return false;

    File f = SPIFFS.open(QUEUE_FILE, FILE_READ);
    if (!f || f.size() == 0) {
        if (f) f.close();
        return false;
    }

    line = f.readStringUntil('\n');
    consumedBytes = f.position();
    f.close();

    line.trim();
    return line.length() > 0;
}

void queueRemoveFirst(size_t consumedBytes) {
    File src = SPIFFS.open(QUEUE_FILE, FILE_READ);
    if (!src) return;

    size_t total = src.size();
    if (consumedBytes >= total) {
        src.close();
        SPIFFS.remove(QUEUE_FILE);
        return;
    }

    src.seek(consumedBytes);
    File tmp = SPIFFS.open(QUEUE_TMP_FILE, FILE_WRITE);
    if (!tmp) {
        src.close();
        return;
    }

    uint8_t buf[256];
    while (src.available()) {
        size_t n = src.read(buf, sizeof(buf));
        tmp.write(buf, n);
    }
    src.close();
    tmp.close();

    SPIFFS.remove(QUEUE_FILE);
    SPIFFS.rename(QUEUE_TMP_FILE, QUEUE_FILE);
}

uint32_t queueCountLines() {
    if (!SPIFFS.exists(QUEUE_FILE)) return 0;
    File f = SPIFFS.open(QUEUE_FILE, FILE_READ);
    if (!f) return 0;

    uint32_t n = 0;
    while (f.available()) {
        f.readStringUntil('\n');
        n++;
    }
    f.close();
    return n;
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
void tryFlushQueue() {
    if (firestoreBusy) return;
    if (WiFi.status() != WL_CONNECTED) return;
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
        Serial.printf("[QUEUE] Corrupt line dropped: %s\n", err.c_str());
        queueRemoveFirst(consumed);
        if (queuedCount > 0) queuedCount--;
        return;
    }

    String ts = rec["ts"] | "";

    // ---- Build the Firestore document ----
    // Use the generic Values::Value type so the document can hold
    // a mix of integer and timestamp fields.
    Document<Values::Value> doc;
    doc.add("sensor1_moisture", Values::Value(Values::IntegerValue((int)rec["s1"])));
    doc.add("sensor2_moisture", Values::Value(Values::IntegerValue((int)rec["s2"])));
    doc.add("sensor3_moisture", Values::Value(Values::IntegerValue((int)rec["s3"])));

    String maskFields = "sensor1_moisture,sensor2_moisture,sensor3_moisture";
    if (ts.length() > 0) {
        doc.add("timestamp", Values::Value(Values::TimestampValue(ts)));
        maskFields += ",timestamp";
    }

    // ---- Update mask ----
    PatchDocumentOptions patchOptions{
        DocumentMask(maskFields),
        DocumentMask(),
        Precondition()
    };

    String documentPath = String(FIRESTORE_COLLECTION) + "/" + GATEWAY_DEVICE_ID;

    pendingConsumedBytes = consumed;
    firestoreBusy = true;

    // The patch function requires Document<Values::Value>&
    Docs.patch(aClient,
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
        queueRemoveFirst(pendingConsumedBytes);
        if (queuedCount > 0) queuedCount--;
    }
    firestoreBusy = false;
}

// =========================================================================
//  FIREBASE AUTH CALLBACK
//
//  Called by FirebaseClient whenever the ServiceAuth token is refreshed,
//  fails, or reports an error. We only need to log it; the library uses
//  app.ready() to gate Firestore writes, so no state machine is required.
// =========================================================================
void authDebugCallback(AsyncResult &aResult) {
    if (!aResult.isResult()) return;

    if (aResult.isError()) {
        Serial.printf("[Auth] FAILED code=%d msg=%s\n",
                      aResult.error().code(),
                      aResult.error().message().c_str());
    } else if (aResult.available()) {
        Serial.printf("[Auth] Token refreshed OK\n");
    }
}

// =========================================================================
//  OLED
// =========================================================================
void updateDisplay() {
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    display.drawStr(0, 10, "Firestore GW v" FW_VERSION);
    display.drawHLine(0, 12, 128);

    int y = 23;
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
        y += 11;
    }

    char statusBuf[32];
    bool wifiOk = (WiFi.status() == WL_CONNECTED);
    bool fbOk   = app.ready();
    snprintf(statusBuf, sizeof(statusBuf), "Wi-Fi:%s  FB:%s",
             wifiOk ? "OK" : "--", fbOk ? "OK" : "--");
    display.drawStr(0, y, statusBuf);
    y += 11;

    char queueBuf[32];
    snprintf(queueBuf, sizeof(queueBuf), "Queue:%-4u Drop:%u", queuedCount, droppedCount);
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