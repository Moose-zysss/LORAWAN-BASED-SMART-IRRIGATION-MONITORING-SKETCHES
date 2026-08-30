#include <heltec.h>
#include <WiFi.h>
#include <SPIFFS.h>
#include <SD.h>                      // <-- added
#include <Ethernet.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

// ===== WiFi =====
#define WIFI_SSID       "Starlink_5GHz"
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
bool sdReady = false;                // <-- added

unsigned long lastNetworkRetry = 0;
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
  // Try multiple speeds
  uint32_t speeds[] = { 4000000 };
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
  // --- SPIFFS ---
  String fileName = DATA_DIR + String(millis()) + ".json";
  File file = SPIFFS.open(fileName, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file: " + fileName);
    return false;
  }
  file.print(jsonData);
  file.close();
  Serial.println("Saved to SPIFFS: " + fileName);

  // --- SD card (append) ---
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
void updateDisplay(const LoRaPayload *payload, bool newData) {
  static unsigned long lastDisplayUpdate = 0;
  if (millis() - lastDisplayUpdate < 500) return;
  lastDisplayUpdate = millis();

  Heltec.display->clear();
  Heltec.display->setTextAlignment(TEXT_ALIGN_LEFT);
  Heltec.display->setFont(ArialMT_Plain_16);
  Heltec.display->drawString(0, 0, "Gateway");
  Heltec.display->drawHorizontalLine(0, 16, 128);

  Heltec.display->setFont(ArialMT_Plain_10);
  int yStart = 22, lineHeight = 14;
  for (int i = 1; i <= 3; i++) {
    int y = yStart + (i - 1) * lineHeight;
    Heltec.display->drawString(0, y, "S" + String(i));
    if (newData && payload) {
      uint8_t moist = (i == 1) ? payload->sensor1_moisture :
                      (i == 2) ? payload->sensor2_moisture :
                      payload->sensor3_moisture;
      uint16_t seq  = (i == 1) ? payload->sensor1_seq :
                      (i == 2) ? payload->sensor2_seq :
                      payload->sensor3_seq;
      if (moist != 0xFF) {
        Heltec.display->drawString(18, y, String(moist) + "%");
        Heltec.display->drawString(70, y, "Seq:" + String(seq));
      } else {
        Heltec.display->drawString(18, y, "--%");
        Heltec.display->drawString(70, y, "Seq:--");
      }
    } else {
      Heltec.display->drawString(18, y, "--%");
      Heltec.display->drawString(70, y, "Seq:--");
    }
  }
  Heltec.display->setFont(ArialMT_Plain_10);
  String status = "Ether:" + String(ethernetReady ? "OK" : "OFF");
  status += " WiFi:" + String(wifiReady ? "OK" : "OFF");
  status += " FB:" + String(firebaseReady ? "OK" : "OFF");
  status += " SD:" + String(sdReady ? "OK" : "OFF");   // <-- added
  status += " P:" + String(countPendingFiles());
  Heltec.display->drawString(0, 60, status);
  Heltec.display->display();
}

// ----------------------------------------------------------------
void setFirebaseClient() {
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
  Serial.println("Firebase initialised");
}

// ----------------------------------------------------------------
bool initEthernet() {
  Ethernet.init(W5500_CS);
  WiFi.macAddress(mac);
  mac[5] += 1;

  Serial.print("Starting Ethernet (DHCP)...");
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
  Serial.print(" OK, IP: ");
  Serial.println(Ethernet.localIP());
  return true;
}

// ----------------------------------------------------------------
void manageNetworks() {
  // ----- Ethernet -----
  if (!ethernetReady) {
    if (millis() - lastNetworkRetry < 10000) return;
    lastNetworkRetry = millis();
    if (initEthernet()) {
      ethernetReady = true;
      if (!firebaseReady) initFirebase();
      else setFirebaseClient();
    }
  } else {
    Ethernet.maintain();
    if ((uint32_t)Ethernet.localIP() == INADDR_NONE) {
      Serial.println("Ethernet lost");
      ethernetReady = false;
      networkReady = false;
      firebaseReady = false;
      setFirebaseClient();
    }
  }

  // ----- WiFi (fallback) -----
  if (!ethernetReady) {
    if (wifiReady) {
      if (WiFi.status() != WL_CONNECTED) {
        wifiReady = false;
        networkReady = false;
        firebaseReady = false;
        Serial.println("WiFi lost");
        setFirebaseClient();
      }
    } else {
      if (millis() - lastNetworkRetry < 5000) return;
      lastNetworkRetry = millis();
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
  }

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
  json.set("sensor1_moisture", payload.sensor1_moisture);
  json.set("sensor2_moisture", payload.sensor2_moisture);
  json.set("sensor3_moisture", payload.sensor3_moisture);
  json.set("sensor1_seq", payload.sensor1_seq);
  json.set("sensor2_seq", payload.sensor2_seq);
  json.set("sensor3_seq", payload.sensor3_seq);
  json.set("timestamp", millis());

  bool sent = false;
  if (networkReady && firebaseReady) {
    if (Firebase.RTDB.setJSON(&fbdo, "/sensor_data", &json)) {
      Serial.println("Data sent to Firebase");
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

  updateDisplay(&payload, true);
  return true;
}

// ----------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] LoRa → Firebase Gateway");

  Heltec.begin(true, false, true, true, LORA_FREQUENCY);
  Heltec.display->flipScreenVertically();
  Heltec.display->clear();
  Heltec.display->setFont(ArialMT_Plain_16);
  Heltec.display->drawString(0, 0, "Initialising");
  Heltec.display->display();

  if (!initSPIFFS()) {
    Heltec.display->clear();
    Heltec.display->drawString(0, 0, "SPIFFS Error");
    Heltec.display->display();
    while (1);
  }

  // ---- LoRa (Heltec driver) ----
  SPI.begin(5, 19, 27, 18);   // sets SCK=5, MOSI=27, MISO=19, CS=18
  LoRa.setPins(18, 14, 26);
  if (!LoRa.begin(LORA_FREQUENCY, true)) {
    Serial.println("LoRa init failed");
    Heltec.display->clear();
    Heltec.display->drawString(0, 0, "LoRa Error");
    Heltec.display->display();
    while (1);
  }
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(LORA_SPREADING);
  LoRa.enableCrc();
  Serial.println("LoRa ready");

  // ---- SD card (same bus) ----
  sdReady = initSD();

  // ---- Network ----
  WiFi.mode(WIFI_STA);
  ethernetReady = false;
  wifiReady = false;
  networkReady = false;
  firebaseReady = false;
  lastNetworkRetry = millis();

  updateDisplay(nullptr, false);
  Serial.println("Gateway ready");
}

// ----------------------------------------------------------------
void loop() {
  manageNetworks();
  processLoRaPacket();

  if (networkReady && firebaseReady && (millis() - lastUploadAttempt > UPLOAD_INTERVAL)) {
    lastUploadAttempt = millis();
    uploadPendingFiles();
    updateDisplay(nullptr, false);
  }

  delay(10);
}