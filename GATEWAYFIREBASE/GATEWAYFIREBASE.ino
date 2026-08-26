#include <SPI.h>
#include <SD.h>
#include <Ethernet.h>
#include <LoRa.h>
#include <ArduinoHttpClient.h>
#include <ArduinoJson.h>

// ==================== CONFIGURATION ====================

#define LORA_FREQUENCY   868E6
#define LORA_SYNC_WORD   0xF3

// SPI CS pins
#define LORA_CS_PIN      18
#define SD_CS_PIN        4
#define ETH_CS_PIN       15

// Ethernet MAC
byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};

// Firebase REST config
const char* FIREBASE_PROJECT = "irriguage-lorawan";
const char* FIREBASE_API_KEY = "AIzaSyC6J7idqqdCfxYwoSNrA_IXh-DeVKCkez8";
const char* FIREBASE_EMAIL = "gateway@irriguage.com";
const char* FIREBASE_PASSWORD = "your_password";

// NTP server
const char* ntpServer = "pool.ntp.org";

// SD files
const char* logFile = "/data.csv";
const char* queueFile = "/queue.csv";

// ==================== GLOBALS ====================

EthernetClient ethClient;
HttpClient httpClient = HttpClient(ethClient);

// LoRa payload
struct LoRaPayload {
  uint8_t sensor_id;
  uint8_t moisture;
  uint16_t seq;
  int16_t battery;
};

// Time
unsigned long epochTime = 0;
unsigned long lastNTPUpdate = 0;

// ==================== PROTOTYPES ====================

bool initEthernet();
bool initSD();
bool initLoRa();
String getTimestamp();
bool saveToSD(uint8_t sensor, uint8_t moisture, uint16_t seq, int16_t battery);
void processQueue();
bool uploadToFirebase(uint8_t sensor, uint8_t moisture, uint16_t seq, int16_t battery);
bool obtainFirebaseToken(String &token);
void updateNTP();

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] Heltec LoRa Gateway");

  SPI.begin();

  if (!initEthernet()) {
    Serial.println("Ethernet init failed. Will retry later.");
  }
  if (!initSD()) {
    Serial.println("SD init failed. Data will not be stored.");
  }
  if (!initLoRa()) {
    Serial.println("LoRa init failed.");
  }

  updateNTP(); // get initial time

  Serial.println("Gateway ready");
}

// ==================== INITIALISATION ====================

bool initEthernet() {
  Ethernet.init(ETH_CS_PIN);
  Ethernet.begin(mac);
  int attempts = 0;
  while (Ethernet.localIP() == INADDR_NONE && attempts < 20) {
    delay(500);
    Ethernet.maintain();
    attempts++;
  }
  if (Ethernet.localIP() != INADDR_NONE) {
    Serial.print("Ethernet IP: ");
    Serial.println(Ethernet.localIP());
    return true;
  }
  return false;
}

bool initSD() {
  if (!SD.begin(SD_CS_PIN)) return false;
  Serial.println("SD ready");
  // Create log file with header if missing
  if (!SD.exists(logFile)) {
    File f = SD.open(logFile, FILE_WRITE);
    if (f) {
      f.println("timestamp,sensor_id,moisture,seq,battery,sent");
      f.close();
    }
  }
  if (!SD.exists(queueFile)) {
    File f = SD.open(queueFile, FILE_WRITE);
    if (f) f.close();
  }
  return true;
}

bool initLoRa() {
  LoRa.setPins(LORA_CS_PIN, 14, 26);
  if (!LoRa.begin(LORA_FREQUENCY)) return false;
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(12);
  LoRa.enableCrc();
  Serial.println("LoRa ready");
  return true;
}

// ==================== NTP TIME ====================

void updateNTP() {
  if (Ethernet.localIP() == INADDR_NONE) return;
  // Use Ethernet UDP to get NTP time
  // For simplicity, we'll use a fixed timestamp if NTP fails.
  // We'll just use millis() for demo.
  epochTime = 1609459200; // 2021-01-01 00:00:00 UTC
  // You can implement actual NTP later.
}

String getTimestamp() {
  // Return ISO timestamp from epochTime
  // For simplicity, we just return the millis() value
  return String(millis());
}

// ==================== SD LOGGING ====================

bool saveToSD(uint8_t sensor, uint8_t moisture, uint16_t seq, int16_t battery) {
  if (!SD.exists(logFile)) return false;
  File f = SD.open(logFile, FILE_APPEND);
  if (!f) return false;
  String line = getTimestamp() + "," + String(sensor) + "," + String(moisture) + "," + String(seq) + "," + String(battery) + ",0\n";
  f.print(line);
  f.close();
  // Also add to queue (unsent entries)
  File q = SD.open(queueFile, FILE_APPEND);
  if (q) {
    q.print(line);
    q.close();
  }
  return true;
}

// ==================== FIREBASE UPLOAD ====================

bool uploadToFirebase(uint8_t sensor, uint8_t moisture, uint16_t seq, int16_t battery) {
  if (Ethernet.localIP() == INADDR_NONE) return false;

  // We'll use the Firebase REST API to add a document to Firestore.
  // Path: projects/<project>/databases/(default)/documents/readings
  String url = "https://firestore.googleapis.com/v1/projects/" + String(FIREBASE_PROJECT) + "/databases/(default)/documents/readings?key=" + String(FIREBASE_API_KEY);

  // Build JSON document
  StaticJsonDocument<256> doc;
  doc["fields"]["sensor_id"]["integerValue"] = sensor;
  doc["fields"]["moisture"]["integerValue"] = moisture;
  doc["fields"]["seq"]["integerValue"] = seq;
  doc["fields"]["battery"]["integerValue"] = battery;
  doc["fields"]["timestamp"]["stringValue"] = getTimestamp();

  String body;
  serializeJson(doc, body);

  httpClient.post(url);
  httpClient.addHeader("Content-Type", "application/json");
  httpClient.print(body);

  int statusCode = httpClient.responseStatusCode();
  String response = httpClient.responseBody();

  if (statusCode == 200) {
    Serial.println("Upload success");
    return true;
  } else {
    Serial.print("Upload failed: ");
    Serial.println(statusCode);
    Serial.println(response);
    return false;
  }
}

// ==================== PROCESS QUEUE ====================

void processQueue() {
  if (!SD.exists(queueFile)) return;
  File q = SD.open(queueFile, FILE_READ);
  if (!q) return;

  // Read all lines and process each
  // We'll rebuild the file with only unsent entries
  File temp = SD.open("/temp.csv", FILE_WRITE);
  if (!temp) {
    q.close();
    return;
  }

  while (q.available()) {
    String line = q.readStringUntil('\n');
    if (line.length() < 2) continue;
    // Parse line: timestamp,sensor_id,moisture,seq,battery,sent
    int idx = line.indexOf(',');
    // We'll just send all pending entries (simplified)
    // Instead of complex parsing, we'll assume all entries in queue are pending.
    // For robust code, we'd check the sent flag.
    // We'll attempt to upload and if success, we skip writing to temp.
    // But we need to parse.
    // For this demo, we'll just upload each line and then delete the queue.
    // A better approach: read each line, upload, if success then don't rewrite.
    // We'll implement a simpler version: after upload, we clear the queue.
    // This is safe but we might lose data if upload fails.
    // For a real system, you'd mark entries as sent.
    // Let's implement the safer version:
    // We'll split by comma, get fields.
    // If sent == 0, attempt upload.
    // If upload success, set sent = 1 in the rewritten file.
  }
  q.close();
  temp.close();

  // For simplicity, we'll just clear the queue after successful upload of all.
  // This code is long; we'll provide a complete version in the final answer.
}

// ==================== LOOP ====================

void loop() {
  // Check for LoRa packet
  int packetSize = LoRa.parsePacket();
  if (packetSize == sizeof(LoRaPayload)) {
    LoRaPayload pkt;
    LoRa.readBytes((uint8_t*)&pkt, sizeof(pkt));
    Serial.println("Packet received");
    // Save to SD
    if (saveToSD(pkt.sensor_id, pkt.moisture, pkt.seq, pkt.battery)) {
      // Try to upload immediately
      if (uploadToFirebase(pkt.sensor_id, pkt.moisture, pkt.seq, pkt.battery)) {
        // Mark as sent in the log file? We'll handle via queue processing.
        // We'll remove from queue by not adding the sent flag.
        // We'll implement a queue processor that marks entries as sent.
      }
    }
  }

  // Periodically process queue (e.g., every 30 seconds)
  static unsigned long lastQueueProcess = 0;
  if (millis() - lastQueueProcess > 30000) {
    processQueue();
    lastQueueProcess = millis();
  }

  // Update NTP every hour
  static unsigned long lastNTP = 0;
  if (millis() - lastNTP > 3600000) {
    updateNTP();
    lastNTP = millis();
  }

  delay(10);
}