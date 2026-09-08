#include <heltec.h>
#include <WiFi.h>
#include <SPIFFS.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>
#include <time.h>

// ================================================================
//  🔑 CONFIGURATION
// ================================================================

#define WIFI_SSID       "Starlink"//"PHIL|Raider"
#define WIFI_PASSWORD   "QwerTy123!"//"RaiderR.06"

#define FIREBASE_API_KEY        "AIzaSyCFKl63zj4vTfxZquEKdjkSyE2qqizkZcw"
#define FIREBASE_PROJECT_ID     "irriguage-lorawan"
#define DEVICE_SERIAL           "IRR-12345"

// Service account (from your JSON)
#define FIREBASE_CLIENT_EMAIL   "firebase-adminsdk-fbsvc@irriguage-lorawan.iam.gserviceaccount.com"
#define FIREBASE_PRIVATE_KEY    "-----BEGIN PRIVATE KEY-----\nMIIEvAIBADANBgkqhkiG9w0BAQEFAASCBKYwggSiAgEAAoIBAQDSXx4ZsD1C61ky\nJQyiLF1Zi5cDIyTb35j2oOLDvWGYyLWRibbm6JXCfRZL96pYcFw49wnFV6AdDlmu\nqUqdamNbTdmom+PNSPRxkM355WJFto/Bw83oqhZdnfs7KAeEL5JjVYW6zvevE07U\nlqsU8TkSti70ewXDLYe6XSXqRypv8WFnPoRuOId1saez9zTYShavpJmWgd49LSf2\nFfDwvTb9QxifxNrmpYrByI/4TUtVtlAZDONmmi6WB0BoTavhXnUzHEyRfizkxBQQ\nWe23dewE3U3KInSWaZYKm0ASsko7dZV7vP/vDECiNtcnfV9pHb7T3uRto2yYxiEq\nxV1pph7bAgMBAAECggEAHmeg8hWGxSU+vwCb0tSWqVqDePCbYyvt77dRDvlQIcTg\neShuRvFWs8Vgc5pYBHA45ALQZrVDbu+kBppxLk8yDQAzdSsSwZjJu6AyJOwCSBEa\nteaW3Am5Mc6jgOlILNKzVagGq/k90w/3VMJx95Tlqs6p+qvNKWhrNYRA9ptShtsY\n/uXo28gPsBHianEKCmfXs/YtI7x8ZWRrrBbktaOtu8Mu1nxNSju+RLjAu2vMK3El\nfITyNh9vxlwz4X5sIRNrqp5gbPeDHiGWTZeEuoKORJlUzV8ek+I0KoK9ohBmUdlD\nuYo49aA0LytVVxfv1hVARIlTrac3FWu+pD3FppXoAQKBgQD3zRihLEeK0bBIxIpu\nUvLv/H2jejNdo8v4cgqJuczRIH1MMAnVgQPOY/jRpZ2xSmvn4g+viPf93yn9w7+S\nhbQUTJbhAdP0jc/WqKvchx5xyoJjOsC48hy09H5oVDUX7ifkaR5hOEQCRpHO4xcl\nPh4DVrBSZuJAYMzRzynhUuxpxwKBgQDZVP0HiUSRnC3YHZoPSulBn8ADP4GGmjjw\nzJ+0trZcXS4pJep8klxRHFMONc6IHmPlQDh66v6SSZFO0Csi4pi8oQ+AAujrpYeU\nWJqLgyv/OUjutAhUNZOUondu9zDcnpytGuQsjlF98UeBSF1kKtyIoT82mDCcvfOU\nHW8b+JNCTQKBgGzt6prHBTf/z1ddlmDC8+oM+wnG6ReLrlkrgHhkhaWUe5/nKhuB\nmDO8/J7kB7rstRx84lpOgn1GAYZ86xS006FsvZJxpEPHpwp8oPfTKc3psIGATUG/\npGDjbUHdam13km+0ydcAzdyWOvhQGVeUw8rB68Z9VY3pP4AnagiT1Dr3AoGAbsX+\n4mR46q7sPwd3iuvn0GcYe49W+cCJ3VKu5HFsqc9kw9xrlGsVWtJREyEh0AeNa0A8\niYpVj0KoKb+4/OL6bsq5F8pj5hhM7rPqscl+F2yfW+uvgxx7yHq23XxpD0pZGXJn\ncr5nkwX0KFU2JOQj3BA0JCOWQ44eJRSLmXottNECgYAwss3qRvEjbLyFb9GAkDj5\nwaBDJMFzaf5fpxN+nACT0Vg6luNU8yzMjO7YZJc/PGCRN6cf1Jyd/wLziH9yiwwb\n3YiJStfwHBNsuKJaRQAXt0gm6pDwSCIgZ14Doinhk3iC4Ee+1vvkZMD86TmemplV\nxJ7NbL1PDBF7zHHrCgi4Vw==\n-----END PRIVATE KEY-----\n"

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

bool wifiReady = false;
bool firebaseReady = false;
bool spiffsReady = false;
bool timeSynced = false;

unsigned long lastWifiAttempt = 0;
const unsigned long WIFI_RETRY_INTERVAL = 10000;
unsigned long wifiStartTime = 0;
bool wifiConnecting = false;

int irrigationThreshold = 45;
bool thresholdReadPending = true;
unsigned long lastThresholdRead = 0;
const unsigned long THRESHOLD_READ_INTERVAL = 60000;

unsigned long lastUploadAttempt = 0;
const unsigned long UPLOAD_INTERVAL = 5000;
const int MAX_FILES_PER_UPLOAD = 5;

enum FirebaseState { FIREBASE_IDLE, FIREBASE_INIT, FIREBASE_AUTH_WAIT, FIREBASE_READY };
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
//  FIREBASE SETUP (SERVICE ACCOUNT) – FIXED
// ================================================================

void startFirebaseInit() {
  Serial.println("📡 Starting Firebase init (service account)...");

  fbdo.setBSSLBufferSize(2048, 1024);
  fbdo.setResponseSize(2048);

  config.host = "firestore.googleapis.com";
  config.api_key = FIREBASE_API_KEY;
  config.database_url = "https://irriguage-lorawan.firebaseio.com";

  config.service_account.data.client_email = FIREBASE_CLIENT_EMAIL;
  config.service_account.data.private_key = FIREBASE_PRIVATE_KEY;
  config.service_account.data.project_id = FIREBASE_PROJECT_ID;

  // Debug prints (no .length() on const char*)
  Serial.printf("Host: %s\n", config.host);
  Serial.printf("API key set: %s\n", config.api_key.length() > 0 ? "yes" : "no");
  Serial.printf("DB URL: %s\n", config.database_url.c_str());
  Serial.printf("Client email: %s\n", config.service_account.data.client_email.c_str());
  Serial.printf("Project ID: %s\n", config.service_account.data.project_id.c_str());
  Serial.printf("Private key length: %d\n", strlen(config.service_account.data.private_key));

  Firebase.begin(&config, &auth);

  firebaseState = FIREBASE_AUTH_WAIT;
  firebaseStartTime = millis();
}

void checkFirebaseAuth() {
  if (firebaseState == FIREBASE_AUTH_WAIT) {
    if (Firebase.ready()) {
      firebaseReady = true;
      firebaseState = FIREBASE_READY;
      Serial.println("✅ Firebase authenticated (service account)!");
      thresholdReadPending = true;
    } else {
      if (strlen(fbdo.errorReason().c_str()) > 0) {
        Serial.printf("Firebase not ready: %s\n", fbdo.errorReason().c_str());
      }
      if (millis() - firebaseStartTime > 15000) {
        firebaseState = FIREBASE_IDLE;
        firebaseReady = false;
        Serial.println("❌ Firebase auth timeout – will retry later");
      }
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
      Serial.println("ℹ️ Threshold doc doesn't exist – will retry later");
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

  fields.set("sensor1_moisture/integerValue", payload.sensor1_moisture);
  fields.set("sensor2_moisture/integerValue", payload.sensor2_moisture);
  fields.set("sensor3_moisture/integerValue", payload.sensor3_moisture);
  fields.set("humidity/integerValue", 45);

  int avg = (payload.sensor1_moisture + payload.sensor2_moisture + payload.sensor3_moisture) / 3;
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
//  OFFLINE QUEUE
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
  if (!wifiReady || !firebaseReady || !spiffsReady) return;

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
      } else {
        Serial.printf("Create failed: %s\n", fbdo.errorReason().c_str());
      }
    } else {
      Serial.printf("Upload failed: %s\n", fbdo.errorReason().c_str());
    }

    if (success) {
      if (SPIFFS.remove("/data/" + fileName)) {
        uploaded++;
        Serial.println("Uploaded & removed: " + fileName);
      }
    } else {
      Serial.println("Keep file for retry: " + fileName);
    }

    file = root.openNextFile();
    delay(10);
  }

  if (uploaded > 0) Serial.printf("Uploaded %d pending files\n", uploaded);
}

// ================================================================
//  NETWORK MANAGEMENT (non‑blocking)
// ================================================================

void manageWiFi() {
  if (wifiReady) {
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi lost");
      wifiReady = false;
      firebaseReady = false;
      firebaseState = FIREBASE_IDLE;
      wifiConnecting = false;
      timeSynced = false;
    }
    return;
  }

  if (!wifiConnecting) {
    if (millis() - lastWifiAttempt >= WIFI_RETRY_INTERVAL) {
      lastWifiAttempt = millis();
      Serial.println("Connecting to WiFi...");
      WiFi.mode(WIFI_STA);
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      wifiConnecting = true;
      wifiStartTime = millis();
    }
  } else {
    if (WiFi.status() == WL_CONNECTED) {
      wifiReady = true;
      wifiConnecting = false;
      Serial.print("WiFi connected, IP: ");
      Serial.println(WiFi.localIP());

      if (!timeSynced) {
        Serial.println("Syncing time via NTP...");
        configTime(0, 0, "pool.ntp.org", "time.nist.gov");
        time_t now = time(nullptr);
        int retry = 0;
        while (now < 8 * 3600 * 2 && retry < 20) {
          delay(500);
          now = time(nullptr);
          retry++;
        }
        if (now > 8 * 3600 * 2) {
          Serial.println("Time synced");
          timeSynced = true;
        } else {
          Serial.println("NTP sync failed – continuing anyway");
        }
      }

      if (firebaseState == FIREBASE_IDLE) {
        startFirebaseInit();
      }
    } else if (millis() - wifiStartTime > 15000) {
      wifiConnecting = false;
      Serial.println("WiFi connection timeout");
    }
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
  if (wifiReady && firebaseReady) {
    String docPath = String("sensors/") + DEVICE_SERIAL;

    if (Firebase.Firestore.patchDocument(&fbdo, FIREBASE_PROJECT_ID, "", docPath.c_str(), jsonString.c_str(), "")) {
      Serial.println("✅ Sent to Firestore");
      sent = true;
    } else {
      if (strstr(fbdo.errorReason().c_str(), "NOT_FOUND") != nullptr) {
        if (Firebase.Firestore.createDocument(&fbdo, FIREBASE_PROJECT_ID, "", "sensors", DEVICE_SERIAL, jsonString.c_str(), "")) {
          Serial.println("✅ Sent to Firestore (created)");
          sent = true;
        } else {
          Serial.printf("❌ Create failed: %s\n", fbdo.errorReason().c_str());
        }
      } else {
        Serial.printf("❌ Firestore error: %s\n", fbdo.errorReason().c_str());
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
  Serial.println("\n[BOOT] LoRa → Firestore Gateway (Service Account)");

  Heltec.begin(false, false, true, true, LORA_FREQUENCY);

  spiffsReady = initSPIFFS();
  if (!spiffsReady) Serial.println("SPIFFS not available – offline storage disabled");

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

  wifiReady = false;
  firebaseReady = false;
  firebaseState = FIREBASE_IDLE;
  lastWifiAttempt = millis();
  wifiConnecting = false;
  timeSynced = false;

  Serial.println("Gateway init Done");
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
}

// ================================================================
//  LOOP
// ================================================================

void loop() {
  manageWiFi();

  if (firebaseState == FIREBASE_AUTH_WAIT) {
    checkFirebaseAuth();
  } else if (firebaseState == FIREBASE_IDLE && wifiReady && !firebaseReady) {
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

  if (wifiReady && firebaseReady && (millis() - lastUploadAttempt > UPLOAD_INTERVAL)) {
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