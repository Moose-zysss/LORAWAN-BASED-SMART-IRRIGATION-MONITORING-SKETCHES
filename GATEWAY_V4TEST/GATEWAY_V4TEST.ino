#include <RadioLib.h>
#include <WiFi.h>
#include <SPIFFS.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>
#include <time.h>

// ================================================================
//  ⚙️  ETHERNET TOGGLE
//  Set to 1 when your W5500 is physically connected & wired.
//  Leave at 0 for WiFi-only operation (no W5500 required).
// ================================================================
#define ENABLE_ETHERNET   0

#if ENABLE_ETHERNET
  #include <Ethernet_Generic.h>
  #define W5500_CS   32
  #define W5500_RST  5
  IPAddress ETH_IP     (192, 168, 1, 200);
  IPAddress ETH_DNS    (192, 168, 1, 1);
  IPAddress ETH_GATEWAY(192, 168, 1, 1);
  IPAddress ETH_SUBNET (255, 255, 255, 0);
#endif

// ================================================================
//  🔑 CONFIGURATION – CHANGE THESE
// ================================================================

// ----- WiFi -----
#define WIFI_SSID         "Starlink_Ext"
#define WIFI_PASSWORD     "QwerTy123!"

// ----- Firebase (Service Account) -----
#define FIREBASE_API_KEY        "AIzaSyCFKl63zj4vTfxZquEKdjkSyE2qqizkZcw"
#define FIREBASE_PROJECT_ID     "irriguage-lorawan"
#define DEVICE_SERIAL           "IRR-12345"

#define FIREBASE_CLIENT_EMAIL   "firebase-adminsdk-fbsvc@irriguage-lorawan.iam.gserviceaccount.com"
#define FIREBASE_PRIVATE_KEY    "-----BEGIN PRIVATE KEY-----\nMIIEvgIBADANBgkqhkiG9w0BAQEFAASCBKgwggSkAgEAAoIBAQDCF4V8oPoujSXr\nCz1cRH1PEmVxU+jsu1jyqm0VeTeKGO+nqa4fyeVlBqUhc6IAGDJPihQs95aE1/5R\n0HupAD0zy/hLVLmEgqhTpWepPNIo/MaPR5Lvh4iQnt9N//GY+Q1WJbYI13bJHkCv\np1PoHKmMlG3t0OSQlkrZINPjrZ9McWxnGGE1A6FceUoYYxiY0zM1GH8WG8w1w+Vb\nwhapojB/AZ9Ij2jFzlK0b97yTozuNtKrF6ajrJIXHebP2HuixEPGHL84B9rI6Gnl\nIqLssBBn6XjelLxfT3Sdqa42qdfsr1xk6Ohi1SEwqJ2IbxXLDZAGWaPaSy8M9HGa\nOW533Z63AgMBAAECggEABdi1Z5pU93fg/VNGam/EpovGhBh5GuqTZ+Aq5DpvEIXe\nK9I4ZMw1tyhGfFKs+YRJm2ooTsJ0XxDY9WTiDC8QD0vm8TVvm9eSpr0MghAG9J0d\n/QA9VrcdpTLseK5anlDCPUkD7BHcI3vXrNlFOcXDQXEWGUsCYBeJA8lcS9DEqlKi\n5so8S1nDF1KTcAqSHTn18sPAX8F09Mgz/QsrkYqskcAJdAVgWaCq1l1p4GuzHz/5\nSqsWpmMIl3uWz0qa9wnHDagZjqTuO/f+e+oOLHYRpS9dprHtUn4TCuV+s2fzPU8/\nQS1TPbI0mXBfEcpPiuWPcW8hF3t0rCoR7AQun7FSgQKBgQDmC1NwBhNNffKQFyrz\nfPj/8BOmIE4JhdY2iVAC9YSGLUIxQzp4p+oqDksiTM/tBBuEj3WFbR08YMDtjCoh\nNZANedfPmqAn+zeML0Pzj0/9Otl1tlQNY0XQzGkstWQ7SZj9d6pvfqL0H2CS/ka5\nEUGa299aJVFt6FlYzWwSlCAnsQKBgQDX/bxP3eRSnzwxfLAr1/7b5OgVm/fSaF6F\n7Km90R1kPRf9fPWezwTzNY0atbdK2BqLE6Fnzuk9CpP4gq0gf5u3mVIk2+F7JoQc\nqLGh5dVXU8zM4AiyAf6d/Fa91cEaEgK5nHUxkyi26s5AaZx73VdBi+dFAtlmzHM7\nSG55KTgu5wKBgEdiwlyj9f95Evl1xwVSBa7eYCqQIcdAue2ohKS2bY55ou3Ij+97\nI+YzE0usjGVffe6P2gcyifz/hT7x3Oz7Qx17buXkdMiTY3RkAnElSswpI+wsTT7u\nTG7zz7to+paPSyN0q/X3VTfuOLjEoUuyuCoHCvNdWzyA+qDc9il5v9SxAoGBAMIt\nRKxwiaGVsiGzPRZNervpkJRMwYERf1jbKMaTRt8k5XpoatC4wHR9wjsu/nd0zHgX\nz9VpeNn9toWFxWsgDbgDSIwGeTGjsMWrCvbHjwKRPd850ddmX6dcggbsMkvjwTto\n4xsMd1/qvD3ANIROuvEce2/ZXeVDDJ1RQq/+VJolAoGBAN9ta7itZpiZmjMY4M+h\nr+ouQzotgNMq4fYp0fJ7U1kRb86omR9Dl8N7b+7beGx8dcokKUIXWPlIn2MQJaGz\ngSigaI3nZ87cY93UIbGVxw2Jb8SKa3iZn+nu30EfaDv5iU4owSyDmE4z+59gD9V5\neeqrAQe115sNM9pQhaKRJefx\n-----END PRIVATE KEY-----\n"

// ----- LoRa (SX1262 on V4) -----
#define LORA_FREQUENCY    868.0
#define LORA_BANDWIDTH    125.0
#define LORA_SPREADING    12
#define LORA_CODING_RATE  5
#define LORA_SYNC_WORD    0xF3
#define LORA_TX_POWER     22

// V4 SX1262 pin mapping
#define RADIO_NSS   8
#define RADIO_SCK   9
#define RADIO_MOSI  10
#define RADIO_MISO  11
#define RADIO_RST   12
#define RADIO_BUSY  13
#define RADIO_DIO1  14

// FEM enable pin
#define FEM_EN_PIN  2

// ================================================================
//  PAYLOAD STRUCTURE
// ================================================================
struct LoRaPayload {
  uint8_t  sensor1_moisture;
  uint8_t  sensor2_moisture;
  uint8_t  sensor3_moisture;
  uint16_t sensor1_seq;
  uint16_t sensor2_seq;
  uint16_t sensor3_seq;
};

// ================================================================
//  GLOBAL OBJECTS
// ================================================================
SX1262 radio = new Module(RADIO_NSS, RADIO_DIO1, RADIO_RST, RADIO_BUSY);

FirebaseData   fbdo;
FirebaseAuth   auth;
FirebaseConfig config;

// Ethernet objects (only used when ENABLE_ETHERNET == 1)
#if ENABLE_ETHERNET
  byte          mac[6];
  EthernetClient ethClient;
#endif

// Network states
bool ethernetReady = false;
bool wifiReady     = false;
bool firebaseReady = false;
bool spiffsReady   = false;
bool timeSynced    = false;   // NEW: tracks whether the system clock has a real NTP-derived time

// Ethernet retry
bool          ethernetConnecting  = false;
unsigned long lastEthernetAttempt = 0;
const unsigned long ETHERNET_RETRY_INTERVAL = 10000;

// WiFi non-blocking state machine
bool          wifiConnecting  = false;
unsigned long lastWifiAttempt = 0;
unsigned long wifiStartTime   = 0;
const unsigned long WIFI_RETRY_INTERVAL = 10000;

// Threshold
int           irrigationThreshold = 45;
bool          thresholdReadPending = true;
unsigned long lastThresholdRead = 0;
const unsigned long THRESHOLD_READ_INTERVAL = 60000;

// Upload
unsigned long lastUploadAttempt = 0;
const unsigned long UPLOAD_INTERVAL = 5000;
const int MAX_FILES_PER_UPLOAD = 5;

// Firebase state machine
enum FirebaseState { FIREBASE_IDLE, FIREBASE_AUTH_WAIT, FIREBASE_READY };
FirebaseState firebaseState = FIREBASE_IDLE;
unsigned long firebaseStartTime = 0;

// ================================================================
//  SPIFFS
// ================================================================
bool initSPIFFS() {
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS mount failed");
    return false;
  }
  if (!SPIFFS.exists("/data")) SPIFFS.mkdir("/data");
  Serial.println("SPIFFS mounted");
  return true;
}

// ================================================================
//  NTP TIME SYNC (required for JWT signature validity)
// ================================================================
bool syncTime() {
  // Fast-fail if we don't have a usable route yet (no default gateway).
  // Avoids burning the full 20s timeout below on a connection we already
  // know can't reach the internet.
  if (WiFi.status() == WL_CONNECTED) {
    IPAddress gw = WiFi.gatewayIP();
    if (gw == IPAddress(0, 0, 0, 0)) {
      Serial.println("⚠️ No default gateway yet - skipping NTP attempt this round");
      return false;
    }
  }

  Serial.print("Syncing time via NTP");
  configTime(0, 0, "pool.ntp.org", "time.nist.gov", "time.google.com");

  time_t now = time(nullptr);
  unsigned long start = millis();
  while (now < 24 * 3600 && millis() - start < 20000) {
    delay(200);
    Serial.print(".");
    now = time(nullptr);
  }
  Serial.println();

  if (now < 24 * 3600) {
    Serial.println("⚠️ Time sync failed – JWT may be rejected");
    return false;
  }

  Serial.printf("✅ Time synced: %s", ctime(&now));
  return true;
}

// ================================================================
//  ETHERNET – WATCHDOG-SAFE INITIALIZATION (only if enabled)
// ================================================================
#if ENABLE_ETHERNET
bool initEthernet() {
  pinMode(W5500_RST, OUTPUT);
  digitalWrite(W5500_RST, LOW);
  delay(10);
  digitalWrite(W5500_RST, HIGH);
  delay(50);

  Ethernet.init(W5500_CS);

  WiFi.macAddress(mac);
  mac[5] += 1;

  Serial.print("Ethernet (static) init...");
  Ethernet.begin(mac, ETH_IP, ETH_DNS, ETH_GATEWAY, ETH_SUBNET);

  if ((uint32_t)Ethernet.localIP() == INADDR_NONE ||
      (uint32_t)Ethernet.localIP() == 0) {
    Serial.println(" Failed (no link or wrong wiring)");
    return false;
  }

  Serial.print(" Success, IP: ");
  Serial.println(Ethernet.localIP());
  return true;
}
#endif

// ================================================================
//  FIREBASE CLIENT SETUP (Ethernet or WiFi)
// ================================================================
void setFirebaseClient() {
#if ENABLE_ETHERNET
  if (ethernetReady) {
    fbdo.setEthernetClient(&ethClient, mac, W5500_CS, -1);
    Serial.println("Firebase client: Ethernet");
    return;
  }
#endif
  // WiFi path — Firebase library auto-uses WiFiClientSecure
  uint8_t dummyMac[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  fbdo.setEthernetClient(nullptr, dummyMac, -1, -1);
  Serial.println("Firebase client: WiFi");
}

void startFirebaseInit() {
  Serial.println("📡 Starting Firebase init...");

  // ---- Larger SSL buffers for the JWT / TLS handshake ----
  fbdo.setBSSLBufferSize(4096, 1024);   // RX = 4096, TX = 1024
  fbdo.setResponseSize(2048);

  setFirebaseClient();

  config.host         = "firestore.googleapis.com";
  config.api_key      = FIREBASE_API_KEY;
  config.database_url = "https://irriguage-lorawan.firebaseio.com";

  config.service_account.data.client_email = FIREBASE_CLIENT_EMAIL;
  config.service_account.data.private_key  = FIREBASE_PRIVATE_KEY;
  config.service_account.data.project_id   = FIREBASE_PROJECT_ID;

  // ---- Let the library manage the WiFi connection ----
  Firebase.reconnectWiFi(true);

  // ---- Longer timeouts (only valid fields in v4.4.17) ----
  config.timeout.serverResponse   = 30 * 1000;   // 30 seconds
  config.timeout.socketConnection = 20 * 1000;   // 20 seconds
  config.timeout.sslHandshake     = 30 * 1000;   // 30 seconds

  config.token_status_callback = tokenStatusCallback;

  Firebase.begin(&config, &auth);

  firebaseState     = FIREBASE_AUTH_WAIT;
  firebaseStartTime = millis();
}

void checkFirebaseAuth() {
  if (firebaseState == FIREBASE_AUTH_WAIT) {
    if (Firebase.ready()) {
      firebaseReady = true;
      firebaseState = FIREBASE_READY;
      Serial.println("✅ Firebase authenticated!");
      thresholdReadPending = true;
    } else if (millis() - firebaseStartTime > 30000) {   // 30s timeout
      firebaseState = FIREBASE_IDLE;
      firebaseReady = false;
      Serial.println("❌ Firebase auth timeout – will retry later");
    }
  }
}

// ================================================================
//  READ THRESHOLD
// ================================================================
void readThresholdFromFirestore() {
  if (!firebaseReady) return;

  String docPath = String("thresholds/") + DEVICE_SERIAL;
  Serial.println("📥 Reading threshold...");

  if (Firebase.Firestore.getDocument(&fbdo, FIREBASE_PROJECT_ID, "", docPath.c_str())) {
    FirebaseJson json;
    json.setJsonData(fbdo.payload());

    FirebaseJsonData jsonData;
    if (json.get(jsonData, "fields/threshold/integerValue")) {
      irrigationThreshold = jsonData.to<int>();
      Serial.printf("📊 Threshold: %d%%\n", irrigationThreshold);
    } else {
      Serial.println("⚠️ Threshold field missing – using default 45");
    }
  } else {
    if (strstr(fbdo.errorReason().c_str(), "NOT_FOUND") == nullptr) {
      Serial.printf("❌ Threshold read error: %s\n", fbdo.errorReason().c_str());
    } else {
      Serial.println("ℹ️ Threshold doc doesn't exist – using default 45");
    }
  }

  thresholdReadPending = false;
  lastThresholdRead    = millis();
}

// ================================================================
//  BUILD FIRESTORE JSON
// ================================================================
String buildFirestoreJson(const LoRaPayload &payload) {
  FirebaseJson doc;
  FirebaseJson fields;

  uint8_t m1 = (payload.sensor1_moisture == 255) ? 0 : payload.sensor1_moisture;
  uint8_t m2 = (payload.sensor2_moisture == 255) ? 0 : payload.sensor2_moisture;
  uint8_t m3 = (payload.sensor3_moisture == 255) ? 0 : payload.sensor3_moisture;

  fields.set("sensor1_moisture/integerValue", m1);
  fields.set("sensor2_moisture/integerValue", m2);
  fields.set("sensor3_moisture/integerValue", m3);
  fields.set("humidity/integerValue", 45);

  int  avg        = (m1 + m2 + m3) / 3;
  bool pumpActive = (avg < irrigationThreshold);
  fields.set("pump1_active/booleanValue", pumpActive);
  fields.set("pump2_active/booleanValue", pumpActive);
  fields.set("pump3_active/booleanValue", pumpActive);
  fields.set("timestamp/integerValue", (int)millis());

  doc.set("fields", fields);

  String jsonString;
  doc.toString(jsonString, false);
  return jsonString;
}

// ================================================================
//  OFFLINE QUEUE (SPIFFS)
// ================================================================
bool savePendingData(const String &jsonData) {
  if (!spiffsReady) return false;
  String fileName = "/data/" + String(millis()) + ".json";
  File file = SPIFFS.open(fileName, FILE_WRITE);
  if (!file) return false;
  file.print(jsonData);
  file.close();
  Serial.println("Saved to SPIFFS: " + fileName);
  return true;
}

void uploadPendingFiles() {
  if ((!ethernetReady && !wifiReady) || !firebaseReady || !spiffsReady) return;

  File root = SPIFFS.open("/data");
  if (!root || !root.isDirectory()) return;

  int    uploaded = 0;
  String docPath  = String("sensors/") + DEVICE_SERIAL;
  File   file     = root.openNextFile();

  while (file && uploaded < MAX_FILES_PER_UPLOAD) {
    String fileName   = String(file.name());
    String jsonString = file.readString();
    file.close();

    bool success = false;
    if (Firebase.Firestore.patchDocument(&fbdo, FIREBASE_PROJECT_ID, "", docPath.c_str(), jsonString.c_str(), "")) {
      success = true;
    } else if (strstr(fbdo.errorReason().c_str(), "NOT_FOUND") != nullptr) {
      if (Firebase.Firestore.createDocument(&fbdo, FIREBASE_PROJECT_ID, "", "sensors", DEVICE_SERIAL, jsonString.c_str(), "")) {
        success = true;
      }
    }

    if (success) {
      if (SPIFFS.remove("/data/" + fileName)) {
        uploaded++;
        Serial.println("Uploaded: " + fileName);
      }
    }
    file = root.openNextFile();
    delay(10);
  }
  if (uploaded > 0) Serial.printf("Uploaded %d pending files\n", uploaded);
}

// ================================================================
//  NETWORK MANAGEMENT
// ================================================================
void manageNetworks() {
#if ENABLE_ETHERNET
  // ---------- ETHERNET (primary) ----------
  if (!ethernetReady) {
    if (!ethernetConnecting) {
      if (millis() - lastEthernetAttempt >= ETHERNET_RETRY_INTERVAL) {
        lastEthernetAttempt = millis();
        ethernetConnecting  = true;
        Serial.println("Starting Ethernet...");
      }
    } else {
      bool result = initEthernet();
      ethernetConnecting = false;

      if (result) {
        ethernetReady = true;
        Serial.println("✅ Ethernet ready");
        if (firebaseState == FIREBASE_IDLE) startFirebaseInit();
        else setFirebaseClient();
      } else {
        ethernetReady = false;
        Serial.println("❌ Ethernet init failed – will retry");
      }
    }
  } else {
    Ethernet.maintain();
    if ((uint32_t)Ethernet.localIP() == INADDR_NONE) {
      Serial.println("Ethernet lost");
      ethernetReady = false;
      firebaseReady = false;
      firebaseState = FIREBASE_IDLE;
    }
  }
#endif

  // ---------- WIFI (primary if Ethernet disabled, fallback otherwise) ----------
#if ENABLE_ETHERNET
  if (!ethernetReady) {
#else
  if (true) {
#endif
    if (!wifiReady) {
      if (!wifiConnecting) {
        if (millis() - lastWifiAttempt >= WIFI_RETRY_INTERVAL) {
          lastWifiAttempt = millis();
          wifiConnecting  = true;
          wifiStartTime   = millis();
          Serial.println("Connecting to WiFi...");
          WiFi.mode(WIFI_STA);
          // FIX: do NOT call WiFi.config() here. On several arduino-esp32
          // core versions, calling WiFi.config() with INADDR_NONE for
          // ip/gateway/subnet (to set custom DNS only) BEFORE WiFi.begin()
          // breaks the DHCP client and leaves localIP() reporting the
          // broadcast address 255.255.255.255 instead of a real lease.
          // We let DHCP complete normally and layer custom DNS on top
          // afterwards (see the WL_CONNECTED branch below).
          WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        }
      } else {
        if (WiFi.status() == WL_CONNECTED) {
          IPAddress ip = WiFi.localIP();
          IPAddress gw = WiFi.gatewayIP();
          bool badLease = (ip == IPAddress(255, 255, 255, 255) ||
                           ip == IPAddress(0, 0, 0, 0) ||
                           gw == IPAddress(0, 0, 0, 0));

          Serial.print("WiFi associated. IP: ");
          Serial.print(ip);
          Serial.print("  Gateway: ");
          Serial.print(gw);
          Serial.print("  Subnet: ");
          Serial.println(WiFi.subnetMask());

          if (badLease) {
            // Associated at the radio layer but DHCP never actually
            // completed. Bail out and retry cleanly instead of limping
            // forward with a dead network (which is what was causing the
            // NTP / Firebase token failures).
            Serial.println("⚠️ No valid DHCP lease (bad IP/gateway) - disconnecting and retrying");
            WiFi.disconnect(true);
            wifiConnecting  = false;
            lastWifiAttempt = millis();
          } else {
            // We have a real lease - now it's safe to layer custom DNS
            // on top, re-applying the real ip/gateway/subnet we were given.
            IPAddress dns1(8, 8, 8, 8);   // Google DNS
            IPAddress dns2(1, 1, 1, 1);   // Cloudflare DNS
            WiFi.config(ip, gw, WiFi.subnetMask(), dns1, dns2);

            wifiReady      = true;
            wifiConnecting = false;
            Serial.print("✅ WiFi connected, IP: ");
            Serial.println(WiFi.localIP());
            Serial.print("   DNS: ");
            Serial.println(WiFi.dnsIP());

            // Sync time BEFORE Firebase init – JWT needs a valid clock.
            // Only proceed to Firebase if the sync actually succeeded;
            // otherwise the background retry in loop() will keep trying
            // and start Firebase once the clock is valid.
            timeSynced = syncTime();
            if (timeSynced) {
              if (firebaseState == FIREBASE_IDLE) startFirebaseInit();
              else setFirebaseClient();
            } else {
              Serial.println("⏳ Time not synced yet - Firebase init deferred, will retry in background");
            }
          }
        } else if (millis() - wifiStartTime > 20000) {   // 20s WiFi timeout
          wifiConnecting = false;
          Serial.println("WiFi connection timeout");
        }
      }
    } else {
      if (WiFi.status() != WL_CONNECTED) {
        Serial.println("WiFi lost");
        wifiReady     = false;
        firebaseReady = false;
        firebaseState = FIREBASE_IDLE;
      }
    }
  }

  if (!ethernetReady && !wifiReady) {
    firebaseReady = false;
    firebaseState = FIREBASE_IDLE;
  }
}

// ================================================================
//  LoRa PACKET PROCESSING
// ================================================================
bool processLoRaPacket() {
  if (!radio.available()) return false;

  LoRaPayload payload;
  int state = radio.readData((uint8_t*)&payload, sizeof(payload));

  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa read error: %d\n", state);
    return false;
  }

  if (radio.getPacketLength() != sizeof(payload)) {
    Serial.println("Invalid packet size");
    return false;
  }

  String jsonString = buildFirestoreJson(payload);

  bool sent         = false;
  bool networkReady = ethernetReady || wifiReady;
  if (networkReady && firebaseReady) {
    String docPath = String("sensors/") + DEVICE_SERIAL;

    if (Firebase.Firestore.patchDocument(&fbdo, FIREBASE_PROJECT_ID, "", docPath.c_str(), jsonString.c_str(), "")) {
      Serial.println("✅ Sent to Firestore");
      sent = true;
    } else {
      if (strstr(fbdo.errorReason().c_str(), "NOT_FOUND") != nullptr) {
        if (Firebase.Firestore.createDocument(&fbdo, FIREBASE_PROJECT_ID, "", "sensors", DEVICE_SERIAL, jsonString.c_str(), "")) {
          Serial.println("✅ Sent to Firestore (created)");
          sent = true;
        }
      }
    }
  }

  if (!sent) {
    savePendingData(jsonString);
    Serial.println("Data saved to SPIFFS (offline)");
  }
  return true;
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n[BOOT] LoRa → Firestore Gateway – V4");
#if ENABLE_ETHERNET
  Serial.println("Mode: Ethernet (primary) + WiFi (fallback)");
#else
  Serial.println("Mode: WiFi only (Ethernet disabled)");
#endif

  // --- Enable FEM ---
  pinMode(FEM_EN_PIN, OUTPUT);
  digitalWrite(FEM_EN_PIN, HIGH);
  delay(10);

  // --- Initialize SPI bus for SX1262 ---
  SPI.begin(RADIO_SCK, RADIO_MISO, RADIO_MOSI, RADIO_NSS);

  // --- Initialize RadioLib SX1262 ---
  Serial.print("Initializing SX1262 ... ");
  int state = radio.begin(LORA_FREQUENCY,
                          LORA_BANDWIDTH,
                          LORA_SPREADING,
                          LORA_CODING_RATE,
                          LORA_SYNC_WORD,
                          LORA_TX_POWER,
                          8);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("failed, code %d\n", state);
    while (1) { delay(10); }
  }
  Serial.println("success!");

  radio.setCRC(true);
  radio.explicitHeader();

  // --- SPIFFS ---
  spiffsReady = initSPIFFS();

  // --- Network state reset ---
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);

  ethernetReady       = false;
  wifiReady           = false;
  firebaseReady       = false;
  timeSynced          = false;
  firebaseState       = FIREBASE_IDLE;
  lastEthernetAttempt = millis();
  lastWifiAttempt     = millis();
  ethernetConnecting  = false;
  wifiConnecting      = false;

  Serial.println("Gateway init Done");
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
}

// ================================================================
//  LOOP
// ================================================================
void loop() {
  manageNetworks();

  // Background retry: if we have network but the clock never got synced
  // (e.g. the very first NTP attempt failed), keep trying periodically
  // instead of letting Firebase repeatedly hit its own internal NTP
  // check and throw "Token error: code: -111 ... NTP server time reading
  // timed out".
  if ((ethernetReady || wifiReady) && !timeSynced) {
    static unsigned long lastTimeSyncAttempt = 0;
    const unsigned long TIME_SYNC_RETRY_INTERVAL = 15000;
    if (millis() - lastTimeSyncAttempt > TIME_SYNC_RETRY_INTERVAL) {
      lastTimeSyncAttempt = millis();
      timeSynced = syncTime();
      if (timeSynced && firebaseState == FIREBASE_IDLE) {
        startFirebaseInit();
      }
    }
  }

  if (firebaseState == FIREBASE_AUTH_WAIT) {
    checkFirebaseAuth();
  } else if (firebaseState == FIREBASE_IDLE && (ethernetReady || wifiReady) && !firebaseReady && timeSynced) {
    static unsigned long lastRetry  = 0;
    static int           retryDelay = 30000;
    if (millis() - lastRetry > (unsigned long)retryDelay) {
      lastRetry = millis();
      Serial.println("Retrying Firebase...");
      startFirebaseInit();
      if (retryDelay < 300000) retryDelay *= 2;
    }
  }

  if (firebaseReady && (thresholdReadPending || millis() - lastThresholdRead > THRESHOLD_READ_INTERVAL)) {
    readThresholdFromFirestore();
  }

  processLoRaPacket();

  if ((ethernetReady || wifiReady) && firebaseReady && (millis() - lastUploadAttempt > UPLOAD_INTERVAL)) {
    lastUploadAttempt = millis();
    uploadPendingFiles();
  }

  static unsigned long lastHeapCheck = 0;
  if (millis() - lastHeapCheck > 10000) {
    lastHeapCheck = millis();
    Serial.printf("💾 Free heap: %d bytes\n", ESP.getFreeHeap());
  }

  delay(10);
}
