#include <heltec.h>
#include <WiFi.h>
#include <Ethernet.h>
#include <SD.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

// ================================================================
//  🔑 CONFIGURATION – CHANGE THESE
// ================================================================

#define WIFI_SSID       "Starlink"
#define WIFI_PASSWORD   "QwerTy123!"

#define FIREBASE_API_KEY        "AIzaSyCFKl63zj4vTfxZquEKdjkSyE2qqizkZcw"
#define PROJECT_ID              "irriguage-lorawan"
#define DEVICE_SERIAL           "IRR-12345"

#define FIREBASE_USER_EMAIL     "abadinesmoosiest@gmail.com"
#define FIREBASE_USER_PASSWORD  "QwerTy123"

#define LORA_FREQUENCY   868E6
#define LORA_SYNC_WORD   0xF3
#define LORA_SPREADING   12

// ----- Ethernet -----
#define W5500_CS        32
#define ETHERNET_TIMEOUT 15000

// ----- SD Card -----
#define SD_CS           4
#define DATA_DIR        "/data/"
#define SD_LOG_FILE     "/logs.txt"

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

bool ethernetReady = false;
bool wifiReady = false;
bool firebaseReady = false;
bool sdReady = false;

unsigned long lastEthernetRetry = 0;
unsigned long lastWifiRetry = 0;
const unsigned long ETHERNET_RETRY_INTERVAL = 15000;
const unsigned long WIFI_RETRY_INTERVAL = 10000;

int irrigationThreshold = 45;
bool thresholdReadPending = true;
unsigned long lastThresholdRead = 0;
const unsigned long THRESHOLD_READ_INTERVAL = 60000;

unsigned long lastUploadAttempt = 0;
const unsigned long UPLOAD_INTERVAL = 5000;

// ================================================================
//  INIT FUNCTIONS
// ================================================================

bool initSD() {
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);
  delay(500);

  uint32_t speeds[] = { 400000, 1000000, 4000000 };
  for (int i = 0; i < 3; i++) {
    if (SD.begin(SD_CS, SPI, speeds[i])) {
      Serial.print("SD mounted at ");
      Serial.print(speeds[i] / 1000);
      Serial.println(" kHz");
      if (!SD.exists(DATA_DIR)) {
        if (SD.mkdir(DATA_DIR)) {
          Serial.println("Created directory: " + String(DATA_DIR));
        } else {
          Serial.println("Failed to create data directory");
        }
      }
      return true;
    }
    SD.end();
    delay(100);
  }
  Serial.println("SD init failed – offline storage disabled");
  return false;
}

bool initEthernet() {
  Ethernet.init(W5500_CS);
  WiFi.macAddress(mac);
  mac[5] += 1;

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
//  FIREBASE SETUP (with Ethernet/WiFi client selection)
// ================================================================

void setFirebaseClient() {
  if (ethernetReady) {
    fbdo.setEthernetClient(&ethClient, mac, W5500_CS, -1);
    Serial.println("Firebase client: Ethernet");
  } else {
    fbdo.setEthernetClient(nullptr, dummyMac, -1, -1); // use WiFi
    Serial.println("Firebase client: WiFi");
  }
}

void initFirebase() {
  setFirebaseClient();

  config.host = "firestore.googleapis.com";
  config.api_key = FIREBASE_API_KEY;
  auth.user.email = FIREBASE_USER_EMAIL;
  auth.user.password = FIREBASE_USER_PASSWORD;

  Firebase.begin(&config, &auth);

  unsigned long start = millis();
  while (!Firebase.ready() && millis() - start < 8000) {
    delay(50);
  }

  if (Firebase.ready()) {
    firebaseReady = true;
    Serial.println("✅ Firebase authenticated!");
  } else {
    firebaseReady = false;
    Serial.println("❌ Firebase auth failed – will retry later");
  }
}

// ================================================================
//  READ THRESHOLD (fixed document path)
// ================================================================

void readThresholdFromFirestore() {
  if (!firebaseReady) return;

  String docPath = String("thresholds/") + DEVICE_SERIAL;

  if (Firebase.Firestore.getDocument(&fbdo, PROJECT_ID, "", docPath.c_str())) {
    FirebaseJson json;
    json.setJsonData(fbdo.payload());

    FirebaseJsonData jsonData;
    if (json.get(jsonData, "fields/threshold/integerValue")) {
      irrigationThreshold = jsonData.to<int>();
      Serial.printf("📊 Read threshold from Firestore: %d%%\n", irrigationThreshold);
    } else {
      Serial.println("⚠️ Threshold field not found – using default 45");
    }
  } else {
    if (strstr(fbdo.errorReason().c_str(), "NOT_FOUND") == nullptr) {
      Serial.printf("❌ Failed to read threshold: %s\n", fbdo.errorReason().c_str());
    } else {
      Serial.println("ℹ️ Threshold document doesn't exist yet – will retry later");
    }
  }

  thresholdReadPending = false;
  lastThresholdRead = millis();
}

// ================================================================
//  BUILD FIRESTORE JSON PAYLOAD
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
//  OFFLINE QUEUE (SD card)
// ================================================================

bool savePendingData(const String &jsonData) {
  if (!sdReady) {
    Serial.println("SD not ready – data lost");
    return false;
  }

  String fileName = DATA_DIR + String(millis()) + ".json";
  File file = SD.open(fileName, FILE_WRITE);
  if (!file) {
    Serial.println("SD write failed for: " + fileName);
    return false;
  }
  file.print(jsonData);
  file.close();
  Serial.println("Saved to SD: " + fileName);

  File logFile = SD.open(SD_LOG_FILE, FILE_APPEND);
  if (logFile) {
    logFile.println(jsonData);
    logFile.close();
  }
  return true;
}

void uploadPendingFiles() {
  if ((!ethernetReady && !wifiReady) || !firebaseReady || !sdReady) return;

  File root = SD.open(DATA_DIR);
  if (!root || !root.isDirectory()) return;

  File file = root.openNextFile();
  int uploaded = 0;
  String docPath = String("sensors/") + DEVICE_SERIAL;

  while (file) {
    String fileName = String(file.name());
    String jsonString = file.readString();
    file.close();

    // Try patch first (update)
    if (Firebase.Firestore.patchDocument(&fbdo, PROJECT_ID, "", docPath.c_str(), jsonString.c_str(), "")) {
      Serial.println("Uploaded: " + fileName);
      if (SD.remove(DATA_DIR + fileName)) uploaded++;
    } else {
      // If document doesn't exist, create it
      if (strstr(fbdo.errorReason().c_str(), "NOT_FOUND") != nullptr) {
        if (Firebase.Firestore.createDocument(&fbdo, PROJECT_ID, "", "sensors", DEVICE_SERIAL, jsonString.c_str(), "")) {
          Serial.println("Uploaded (created): " + fileName);
          if (SD.remove(DATA_DIR + fileName)) uploaded++;
        } else {
          Serial.printf("Create failed: %s\n", fbdo.errorReason().c_str());
        }
      } else {
        Serial.printf("Upload failed: %s\n", fbdo.errorReason().c_str());
      }
    }
    file = root.openNextFile();
    delay(10);
  }
  if (uploaded > 0) Serial.printf("Uploaded %d pending files\n", uploaded);
}

// ================================================================
//  NETWORK MANAGEMENT (Ethernet + WiFi fallback)
// ================================================================

void manageNetworks() {
  // ----- Ethernet (primary) -----
  if (!ethernetReady) {
    if (millis() - lastEthernetRetry >= ETHERNET_RETRY_INTERVAL) {
      lastEthernetRetry = millis();
      if (initEthernet()) {
        ethernetReady = true;
        if (!firebaseReady) initFirebase();
        else setFirebaseClient();
        thresholdReadPending = true;
      }
    }
  } else {
    Ethernet.maintain();
    if ((uint32_t)Ethernet.localIP() == INADDR_NONE) {
      Serial.println("Ethernet lost");
      ethernetReady = false;
      if (!wifiReady) {
        firebaseReady = false;
      }
      setFirebaseClient();
    }
  }

  // ----- WiFi (fallback) -----
  if (!wifiReady) {
    if (millis() - lastWifiRetry >= WIFI_RETRY_INTERVAL) {
      lastWifiRetry = millis();
      Serial.println("Connecting to WiFi...");
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      unsigned long start = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
        delay(50);
      }
      if (WiFi.status() == WL_CONNECTED) {
        wifiReady = true;
        Serial.print("WiFi connected, IP: ");
        Serial.println(WiFi.localIP());
        if (!firebaseReady) initFirebase();
        else setFirebaseClient();
        thresholdReadPending = true;
      } else {
        Serial.println("WiFi connection failed");
        wifiReady = false;
      }
    }
  } else {
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi lost");
      wifiReady = false;
      if (!ethernetReady) {
        firebaseReady = false;
      }
      setFirebaseClient();
    }
  }

  // If neither network is ready, Firebase is not ready
  if (!ethernetReady && !wifiReady) {
    firebaseReady = false;
  }
}

// ================================================================
//  LoRa PACKET PROCESSING (with patch + fallback)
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
  if ((ethernetReady || wifiReady) && firebaseReady) {
    String docPath = String("sensors/") + DEVICE_SERIAL;

    if (Firebase.Firestore.patchDocument(&fbdo, PROJECT_ID, "", docPath.c_str(), jsonString.c_str(), "")) {
      Serial.println("✅ Sent to Firestore: Done (updated)");
      sent = true;
    } else {
      if (strstr(fbdo.errorReason().c_str(), "NOT_FOUND") != nullptr) {
        if (Firebase.Firestore.createDocument(&fbdo, PROJECT_ID, "", "sensors", DEVICE_SERIAL, jsonString.c_str(), "")) {
          Serial.println("✅ Sent to Firestore: Done (created)");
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
    Serial.println("Data saved to SD (offline)");
  }
  return true;
}

// ================================================================
//  SETUP
// ================================================================

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] LoRa → Firestore Gateway (Ethernet + WiFi + SD)");

  Heltec.begin(false, false, true, true, LORA_FREQUENCY);

  // ---- SD card ----
  SPI.begin(5, 19, 27, 18);   // VSPI pins
  sdReady = initSD();

  // ---- LoRa ----
  LoRa.setPins(18, 14, 26);
  if (!LoRa.begin(LORA_FREQUENCY, true)) {
    Serial.println("LoRa init failed");
    while (1);
  }
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(LORA_SPREADING);
  LoRa.enableCrc();
  Serial.println("LoRa init done");

  // ---- Networks ----
  WiFi.mode(WIFI_STA);
  ethernetReady = false;
  wifiReady = false;
  firebaseReady = false;
  lastEthernetRetry = millis();
  lastWifiRetry = millis();

  Serial.println("Gateway init Done");
}

// ================================================================
//  LOOP
// ================================================================

void loop() {
  manageNetworks();

  if (firebaseReady && (thresholdReadPending || millis() - lastThresholdRead > THRESHOLD_READ_INTERVAL)) {
    readThresholdFromFirestore();
  }

  processLoRaPacket();

  if ((ethernetReady || wifiReady) && firebaseReady && (millis() - lastUploadAttempt > UPLOAD_INTERVAL)) {
    lastUploadAttempt = millis();
    uploadPendingFiles();
  }

  delay(10);
}