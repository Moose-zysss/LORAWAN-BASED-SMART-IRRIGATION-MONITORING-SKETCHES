#include <heltec.h>
#include <WiFi.h>
#include <Ethernet.h>
#include <SPIFFS.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>
#include <time.h>

// ================================================================
//  🔑 CONFIGURATION – CHANGE THESE
// ================================================================

// ----- Ethernet -----
#define W5500_CS        32
#define ETHERNET_TIMEOUT 15000

// ----- WiFi (fallback) -----
#define WIFI_SSID       "Starlink"          // Your WiFi SSID
#define WIFI_PASSWORD   "QwerTy123!"        // Your WiFi password

// ----- Firebase (Service Account) -----
#define FIREBASE_API_KEY        "AIzaSyCFKl63zj4vTfxZquEKdjkSyE2qqizkZcw"
#define FIREBASE_PROJECT_ID     "irriguage-lorawan"
#define DEVICE_SERIAL           "IRR-12345"

#define FIREBASE_CLIENT_EMAIL   "firebase-adminsdk-fbsvc@irriguage-lorawan.iam.gserviceaccount.com"
#define FIREBASE_PRIVATE_KEY    "-----BEGIN PRIVATE KEY-----\nMIIEvAIBADANBgkqhkiG9w0BAQEFAASCBKYwggSiAgEAAoIBAQDSXx4ZsD1C61ky\nJQyiLF1Zi5cDIyTb35j2oOLDvWGYyLWRibbm6JXCfRZL96pYcFw49wnFV6AdDlmu\nqUqdamNbTdmom+PNSPRxkM355WJFto/Bw83oqhZdnfs7KAeEL5JjVYW6zvevE07U\nlqsU8TkSti70ewXDLYe6XSXqRypv8WFnPoRuOId1saez9zTYShavpJmWgd49LSf2\nFfDwvTb9QxifxNrmpYrByI/4TUtVtlAZDONmmi6WB0BoTavhXnUzHEyRfizkxBQQ\nWe23dewE3U3KInSWaZYKm0ASsko7dZV7vP/vDECiNtcnfV9pHb7T3uRto2yYxiEq\nxV1pph7bAgMBAAECggEAHmeg8hWGxSU+vwCb0tSWqVqDePCbYyvt77dRDvlQIcTg\neShuRvFWs8Vgc5pYBHA45ALQZrVDbu+kBppxLk8yDQAzdSsSwZjJu6AyJOwCSBEa\nteaW3Am5Mc6jgOlILNKzVagGq/k90w/3VMJx95Tlqs6p+qvNKWhrNYRA9ptShtsY\n/uXo28gPsBHianEKCmfXs/YtI7x8ZWRrrBbktaOtu8Mu1nxNSju+RLjAu2vMK3El\nfITyNh9vxlwz4X5sIRNrqp5gbPeDHiGWTZeEuoKORJlUzV8ek+I0KoK9ohBmUdlD\nuYo49aA0LytVVxfv1hVARIlTrac3FWu+pD3FppXoAQKBgQD3zRihLEeK0bBIxIpu\nUvLv/H2jejNdo8v4cgqJuczRIH1MMAnVgQPOY/jRpZ2xSmvn4g+viPf93yn9w7+S\nhbQUTJbhAdP0jc/WqKvchx5xyoJjOsC48hy09H5oVDUX7ifkaR5hOEQCRpHO4xcl\nPh4DVrBSZuJAYMzRzynhUuxpxwKBgQDZVP0HiUSRnC3YHZoPSulBn8ADP4GGmjjw\nzJ+0trZcXS4pJep8klxRHFMONc6IHmPlQDh66v6SSZFO0Csi4pi8oQ+AAujrpYeU\nWJqLgyv/OUjutAhUNZOUondu9zDcnpytGuQsjlF98UeBSF1kKtyIoT82mDCcvfOU\nHW8b+JNCTQKBgGzt6prHBTf/z1ddlmDC8+oM+wnG6ReLrlkrgHhkhaWUe5/nKhuB\nmDO8/J7kB7rstRx84lpOgn1GAYZ86xS006FsvZJxpEPHpwp8oPfTKc3psIGATUG/\npGDjbUHdam13km+0ydcAzdyWOvhQGVeUw8rB68Z9VY3pP4AnagiT1Dr3AoGAbsX+\n4mR46q7sPwd3iuvn0GcYe49W+cCJ3VKu5HFsqc9kw9xrlGsVWtJREyEh0AeNa0A8\niYpVj0KoKb+4/OL6bsq5F8pj5hhM7rPqscl+F2yfW+uvgxx7yHq23XxpD0pZGXJn\ncr5nkwX0KFU2JOQj3BA0JCOWQ44eJRSLmXottNECgYAwss3qRvEjbLyFb9GAkDj5\nwaBDJMFzaf5fpxN+nACT0Vg6luNU8yzMjO7YZJc/PGCRN6cf1Jyd/wLziH9yiwwb\n3YiJStfwHBNsuKJaRQAXt0gm6pDwSCIgZ14Doinhk3iC4Ee+1vvkZMD86TmemplV\nxJ7NbL1PDBF7zHHrCgi4Vw==\n-----END PRIVATE KEY-----\n"

// ----- LoRa -----
#define LORA_FREQUENCY   868E6
#define LORA_SYNC_WORD   0xF3
#define LORA_SPREADING   12

// ================================================================
//  PAYLOAD STRUCTURE
// ================================================================
struct LoRaPayload {
  uint8_t sensor1_moisture;
  uint8_t sensor2_moisture;
  uint8_t sensor3_moisture;
  uint16_t sensor1_seq;
  uint16_t sensor2_seq;
  uint16_t sensor3_seq;
};

// ================================================================
//  GLOBAL OBJECTS
// ================================================================
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// Ethernet
byte mac[6];
EthernetClient ethClient;
uint8_t dummyMac[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

// Network states
bool ethernetReady = false;
bool wifiReady = false;
bool firebaseReady = false;
bool spiffsReady = false;
bool timeSynced = false;

// Non‑blocking Ethernet init
bool ethernetConnecting = false;
unsigned long lastEthernetAttempt = 0;
unsigned long ethernetStartTime = 0;
const unsigned long ETHERNET_RETRY_INTERVAL = 10000;

// Non‑blocking WiFi init
bool wifiConnecting = false;
unsigned long lastWifiAttempt = 0;
unsigned long wifiStartTime = 0;
const unsigned long WIFI_RETRY_INTERVAL = 10000;

int irrigationThreshold = 45;
bool thresholdReadPending = true;
unsigned long lastThresholdRead = 0;
const unsigned long THRESHOLD_READ_INTERVAL = 60000;

unsigned long lastUploadAttempt = 0;
const unsigned long UPLOAD_INTERVAL = 5000;
const int MAX_FILES_PER_UPLOAD = 5;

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
//  NETWORK INIT FUNCTIONS (non‑blocking)
// ================================================================

bool initEthernet() {
  Ethernet.init(W5500_CS);
  WiFi.macAddress(mac);
  mac[5] += 1; // avoid conflict with WiFi

  Serial.print("Ethernet(DHCP) init...");
  if (Ethernet.begin(mac) == 0) {
    Serial.println(" Failed");
    return false;
  }
  unsigned long start = millis();
  while ((uint32_t)Ethernet.localIP() == INADDR_NONE && millis() - start < ETHERNET_TIMEOUT) {
    delay(50);
    Ethernet.maintain();
  }
  if ((uint32_t)Ethernet.localIP() == INADDR_NONE) {
    Serial.println(" DHCP timeout");
    return false;
  }
  Serial.print(" Success, IP: ");
  Serial.println(Ethernet.localIP());
  return true;
}

// ================================================================
//  FIREBASE CLIENT SETUP (Ethernet or WiFi)
// ================================================================

void setFirebaseClient() {
  if (ethernetReady) {
    fbdo.setEthernetClient(&ethClient, mac, W5500_CS, -1);
    Serial.println("Firebase client: Ethernet");
  } else {
    // WiFi
    fbdo.setEthernetClient(nullptr, dummyMac, -1, -1);
    Serial.println("Firebase client: WiFi");
  }
}

void startFirebaseInit() {
  Serial.println("📡 Starting Firebase init...");

  fbdo.setBSSLBufferSize(2048, 1024);
  fbdo.setResponseSize(2048);
  setFirebaseClient();

  config.host = "firestore.googleapis.com";
  config.api_key = FIREBASE_API_KEY;
  config.database_url = "https://irriguage-lorawan.firebaseio.com";

  config.service_account.data.client_email = FIREBASE_CLIENT_EMAIL;
  config.service_account.data.private_key = FIREBASE_PRIVATE_KEY;
  config.service_account.data.project_id = FIREBASE_PROJECT_ID;

  Firebase.begin(&config, &auth);

  firebaseState = FIREBASE_AUTH_WAIT;
  firebaseStartTime = millis();
}

void checkFirebaseAuth() {
  if (firebaseState == FIREBASE_AUTH_WAIT) {
    if (Firebase.ready()) {
      firebaseReady = true;
      firebaseState = FIREBASE_READY;
      Serial.println("✅ Firebase authenticated!");
      thresholdReadPending = true;
    } else if (millis() - firebaseStartTime > 15000) {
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
  lastThresholdRead = millis();
}

// ================================================================
//  BUILD FIRESTORE JSON
// ================================================================

String buildFirestoreJson(const LoRaPayload &payload) {
  FirebaseJson doc;
  FirebaseJson fields;

  // Get moisture values, replace 255 with 0 (sensor off)
  uint8_t m1 = (payload.sensor1_moisture == 255) ? 0 : payload.sensor1_moisture;
  uint8_t m2 = (payload.sensor2_moisture == 255) ? 0 : payload.sensor2_moisture;
  uint8_t m3 = (payload.sensor3_moisture == 255) ? 0 : payload.sensor3_moisture;

  fields.set("sensor1_moisture/integerValue", m1);
  fields.set("sensor2_moisture/integerValue", m2);
  fields.set("sensor3_moisture/integerValue", m3);
  fields.set("humidity/integerValue", 45);

  int avg = (m1 + m2 + m3) / 3;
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

  int uploaded = 0;
  String docPath = String("sensors/") + DEVICE_SERIAL;
  File file = root.openNextFile();

  while (file && uploaded < MAX_FILES_PER_UPLOAD) {
    String fileName = String(file.name());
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
//  NETWORK MANAGEMENT (Ethernet + WiFi, non‑blocking)
// ================================================================

void manageNetworks() {
  // ----- ETHERNET (primary) -----
  if (!ethernetReady) {
    if (!ethernetConnecting) {
      if (millis() - lastEthernetAttempt >= ETHERNET_RETRY_INTERVAL) {
        lastEthernetAttempt = millis();
        ethernetConnecting = true;
        ethernetStartTime = millis();
        Serial.println("Starting Ethernet...");
      }
    } else {
      // Actually perform the blocking init (but with small steps)
      // We'll call initEthernet() which has its own loops – but we keep it non‑blocking by only trying once per call.
      // To make it truly non‑blocking, we'd need a state machine inside initEthernet, but it's acceptable to have a single blocking init attempt with timeout.
      // We'll use a non‑blocking alternative: we'll call initEthernet() here and it will block up to ETHERNET_TIMEOUT.
      // This is a trade‑off: it blocks the loop for up to 15 seconds if DHCP fails. 
      // Since this only happens on retry, it's acceptable.
      bool result = initEthernet();
      ethernetConnecting = false;
      if (result) {
        ethernetReady = true;
        Serial.println("✅ Ethernet ready");
        // If Firebase was idle, re‑init
        if (firebaseState == FIREBASE_IDLE) {
          startFirebaseInit();
        } else {
          setFirebaseClient();
        }
      } else {
        ethernetReady = false;
        Serial.println("❌ Ethernet init failed");
      }
    }
  } else {
    // Maintain Ethernet
    Ethernet.maintain();
    if ((uint32_t)Ethernet.localIP() == INADDR_NONE) {
      Serial.println("Ethernet lost");
      ethernetReady = false;
      firebaseReady = false;
      firebaseState = FIREBASE_IDLE;
      // Fallback to WiFi if available
    }
  }

  // ----- WIFI (fallback) -----
  if (!ethernetReady) {
    if (!wifiReady) {
      if (!wifiConnecting) {
        if (millis() - lastWifiAttempt >= WIFI_RETRY_INTERVAL) {
          lastWifiAttempt = millis();
          wifiConnecting = true;
          wifiStartTime = millis();
          Serial.println("Connecting to WiFi (fallback)...");
          WiFi.mode(WIFI_STA);
          WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        }
      } else {
        if (WiFi.status() == WL_CONNECTED) {
          wifiReady = true;
          wifiConnecting = false;
          Serial.print("WiFi connected, IP: ");
          Serial.println(WiFi.localIP());

          if (firebaseState == FIREBASE_IDLE) {
            startFirebaseInit();
          } else {
            setFirebaseClient();
          }
        } else if (millis() - wifiStartTime > 15000) {
          wifiConnecting = false;
          Serial.println("WiFi connection timeout");
        }
      }
    } else {
      if (WiFi.status() != WL_CONNECTED) {
        Serial.println("WiFi lost");
        wifiReady = false;
        firebaseReady = false;
        firebaseState = FIREBASE_IDLE;
      }
    }
  } else {
    // Ethernet is ready, ensure WiFi is disconnected to save power? Not required.
    // If WiFi was connected, we can keep it or disconnect – we'll keep it as standby.
  }

  // If neither network is ready, Firebase cannot be ready
  if (!ethernetReady && !wifiReady) {
    firebaseReady = false;
    firebaseState = FIREBASE_IDLE;
  }
}

// ================================================================
//  LoRa PACKET PROCESSING
// ================================================================

bool processLoRaPacket() {
  int packetSize = LoRa.parsePacket();
  if (packetSize == 0) return false;

  if (packetSize != sizeof(LoRaPayload)) {
    Serial.println("Invalid packet size");
    return false;
  }

  LoRaPayload payload;
  int index = 0;
  while (LoRa.available()) {
    ((uint8_t*)&payload)[index++] = LoRa.read();
  }
  if (index != sizeof(payload)) {
    Serial.println("Incomplete packet");
    return false;
  }

  String jsonString = buildFirestoreJson(payload);

  bool sent = false;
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
  Serial.println("\n[BOOT] LoRa → Firestore Gateway (Ethernet + WiFi)");

  Heltec.begin(false, false, true, true, LORA_FREQUENCY);

  spiffsReady = initSPIFFS();

  SPI.begin(5, 19, 27, 18);
  LoRa.setPins(18, 14, 26);
  if (!LoRa.begin(LORA_FREQUENCY, true)) {
    Serial.println("LoRa init failed");
    while (1);
  }
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(LORA_SPREADING);
  LoRa.enableCrc();
  Serial.println("LoRa init done");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);

  ethernetReady = false;
  wifiReady = false;
  firebaseReady = false;
  firebaseState = FIREBASE_IDLE;
  lastEthernetAttempt = millis();
  lastWifiAttempt = millis();
  ethernetConnecting = false;
  wifiConnecting = false;
  timeSynced = false;

  Serial.println("Gateway init Done");
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
}

// ================================================================
//  LOOP
// ================================================================

void loop() {
  manageNetworks();

  if (firebaseState == FIREBASE_AUTH_WAIT) {
    checkFirebaseAuth();
  } else if (firebaseState == FIREBASE_IDLE && (ethernetReady || wifiReady) && !firebaseReady) {
    static unsigned long lastRetry = 0;
    static int retryDelay = 30000;
    if (millis() - lastRetry > retryDelay) {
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