#include <heltec.h>
#include <WiFi.h>
#include <SPIFFS.h>
#include <SD.h>
#include <Ethernet.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

// ===== WiFi =====
#define WIFI_SSID       "Starlink"
#define WIFI_PASSWORD   "QwerTy123!"

// ===== Ethernet =====
#define W5500_CS        32
#define ETHERNET_TIMEOUT 10000

// ===== SD card (same SPI bus, CS=4) =====
#define SD_CS           4
#define SD_LOG_FILE     "/logs.txt"

// ===== Firebase =====
#define FIREBASE_HOST   "https://irriguage-lorawan-default-rtdb.firebaseio.com/"
#define FIREBASE_AUTH   "D3V0fv7s18pDRQcz2GibAj1QHIcOX3tjxOfP4W76"

// ===== LoRa =====
#define LORA_FREQUENCY   868E6
#define LORA_SYNC_WORD   0xF3
#define LORA_SPREADING   12

// ===== Payload =====
struct LoRaPayload {
  uint8_t sensor1_moisture;
  uint8_t sensor2_moisture;
  uint8_t sensor3_moisture;
  uint16_t sensor1_seq;
  uint16_t sensor2_seq;
  uint16_t sensor3_seq;
};

// ===== Firebase objects =====
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// ===== Network states =====
bool ethernetReady = false;
bool wifiReady = false;
bool networkReady = false;
bool firebaseReady = false;
bool sdReady = false;

// Separate retry timers for Ethernet and WiFi
unsigned long lastEthernetRetry = 0;
unsigned long lastWifiRetry = 0;
const unsigned long ETHERNET_RETRY_INTERVAL = 10000; // 10s
const unsigned long WIFI_RETRY_INTERVAL = 5000;      // 5s

unsigned long lastUploadAttempt = 0;
const unsigned long UPLOAD_INTERVAL = 5000;

// ===== SPIFFS =====
const String DATA_DIR = "/data/";

// ===== Ethernet MAC =====
byte mac[6];
EthernetClient ethClient;
uint8_t dummyMac[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

// ----------------------------------------------------------------
bool initSPIFFS() {
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS mount failed");
    return false;
  }
  if (!SPIFFS.exists(DATA_DIR)) SPIFFS.mkdir(DATA_DIR);
  return true;
}

// ===== SD initialisation =====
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
      return true;
    }
    SD.end();
    delay(100);
  }
  Serial.println("SD init failed – will continue without SD");
  return false;
}

// ===== Save to SPIFFS + SD =====
bool savePendingData(const String &jsonData) {
  String fileName = DATA_DIR + String(millis()) + ".json";
  File file = SPIFFS.open(fileName, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file: " + fileName);
    return false;
  }
  file.print(jsonData);
  file.close();
  Serial.println("Saved to SPIFFS: " + fileName);

  if (sdReady) {
    File sdFile = SD.open(SD_LOG_FILE, FILE_APPEND);
    if (sdFile) {
      sdFile.println(jsonData);
      sdFile.close();
      Serial.println("Appended to SD log");
    } else {
      Serial.println("SD write failed");
    }
  }
  return true;
}

// ----------------------------------------------------------------
void uploadPendingFiles() {
  if (!networkReady || !firebaseReady) return;

  File root = SPIFFS.open(DATA_DIR);
  if (!root || !root.isDirectory()) {
    Serial.println("Data directory error");
    return;
  }

  File file = root.openNextFile();
  int uploaded = 0;
  while (file) {
    String fileName = String(file.name());
    String jsonString = file.readString();
    file.close();

    FirebaseJson json;
    json.setJsonData(jsonString);

    if (Firebase.RTDB.setJSON(&fbdo, "/sensor_data", &json)) {
      Serial.println("Uploaded: " + fileName);
      if (SPIFFS.remove(DATA_DIR + fileName)) uploaded++;
      else Serial.println("Delete failed: " + fileName);
    } else {
      Serial.println("Upload failed: " + fileName);
    }
    file = root.openNextFile();
    delay(10);
  }
  if (uploaded > 0) Serial.printf("Uploaded %d pending files\n", uploaded);
}

int countPendingFiles() {
  File root = SPIFFS.open(DATA_DIR);
  if (!root || !root.isDirectory()) return 0;
  File file = root.openNextFile();
  int count = 0;
  while (file) { count++; file = root.openNextFile(); }
  return count;
}

// ----------------------------------------------------------------
void setFirebaseClient() {
  // Prefer Ethernet if available, otherwise WiFi
  if (ethernetReady) {
    fbdo.setEthernetClient(&ethClient, mac, W5500_CS, -1);
    Serial.println("Firebase client: Ethernet");
  } else {
    fbdo.setEthernetClient(nullptr, dummyMac, -1, -1);
    Serial.println("Firebase client: WiFi (default)");
  }
}

void initFirebase() {
  setFirebaseClient();
  config.host = FIREBASE_HOST;
  config.signer.tokens.legacy_token = FIREBASE_AUTH;
  Firebase.begin(&config, &auth);
  firebaseReady = true;
  Serial.println("Firebase init -done");
}

// ----------------------------------------------------------------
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
    delay(100);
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

// ----------------------------------------------------------------
void manageNetworks() {
  // ----- ETHERNET (independent retry) -----
  if (!ethernetReady) {
    if (millis() - lastEthernetRetry >= ETHERNET_RETRY_INTERVAL) {
      lastEthernetRetry = millis();
      if (initEthernet()) {
        ethernetReady = true;
        if (!firebaseReady) initFirebase();
        else setFirebaseClient();
      }
    }
  } else {
    Ethernet.maintain();
    if ((uint32_t)Ethernet.localIP() == INADDR_NONE) {
      Serial.println("Ethernet lost");
      ethernetReady = false;
      // Do not clear firebaseReady immediately – let WiFi take over
      if (!wifiReady) {
        firebaseReady = false;
        networkReady = false;
      }
      setFirebaseClient(); // switch to WiFi if available
    }
  }

  // ----- WIFI (independent, tried even if Ethernet is ready) -----
  if (!wifiReady) {
    if (millis() - lastWifiRetry >= WIFI_RETRY_INTERVAL) {
      lastWifiRetry = millis();
      Serial.println("Connecting to WiFi...");
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      unsigned long start = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
        delay(100);
      }
      if (WiFi.status() == WL_CONNECTED) {
        wifiReady = true;
        Serial.print("WiFi connected, IP: ");
        Serial.println(WiFi.localIP());
        if (!firebaseReady) initFirebase();
        else setFirebaseClient();
      } else {
        Serial.println("WiFi connection failed");
        wifiReady = false;
      }
    }
  } else {
    // WiFi was connected – check if still alive
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi lost");
      wifiReady = false;
      if (!ethernetReady) {
        firebaseReady = false;
        networkReady = false;
      }
      setFirebaseClient();
    }
  }

  // ---- networkReady = true if at least one interface is up ----
  networkReady = (ethernetReady || wifiReady);
  if (!networkReady) {
    firebaseReady = false;
  }
}

// ----------------------------------------------------------------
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

  FirebaseJson json;
  json.set("SR1", payload.sensor1_moisture);
  json.set("SR2", payload.sensor2_moisture);
  json.set("SR3", payload.sensor3_moisture);
  json.set("SR1_Seq", payload.sensor1_seq);
  json.set("SR2_Seq", payload.sensor2_seq);
  json.set("SR#_Seq", payload.sensor3_seq);
  json.set("timestamp", millis());

  bool sent = false;
  if (networkReady && firebaseReady) {
    if (Firebase.RTDB.setJSON(&fbdo, "/sensor_data", &json)) {
      Serial.println("Sent to remote: Done");
      sent = true;
    } else {
      Serial.printf("Firebase error: %s\n", fbdo.errorReason().c_str());
    }
  }

  if (!sent) {
    String jsonString;
    json.toString(jsonString, false);
    if (savePendingData(jsonString)) {
      Serial.println("Data saved to SPIFFS (offline)");
    }
  }
  return true;
}

// ----------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] LoRa → Firebase Gateway (Eth+WiFi)");

  // ---- Heltec initialisation: display OFF ----
  Heltec.begin(false, false, true, true, LORA_FREQUENCY);

  if (!initSPIFFS()) {
    Serial.println("SPIFFS Error – halting");
    while (1);
  }

  // ---- LoRa (Heltec driver) ----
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

  // ---- SD card ----
  sdReady = initSD();

  // ---- Network (both interfaces start independently) ----
  WiFi.mode(WIFI_STA);
  ethernetReady = false;
  wifiReady = false;
  networkReady = false;
  firebaseReady = false;
  lastEthernetRetry = millis();
  lastWifiRetry = millis();

  Serial.println("Gateway init Done");
}

// ----------------------------------------------------------------
void loop() {
  manageNetworks();
  processLoRaPacket();

  if (networkReady && firebaseReady && (millis() - lastUploadAttempt > UPLOAD_INTERVAL)) {
    lastUploadAttempt = millis();
    uploadPendingFiles();
  }

  delay(10);
}