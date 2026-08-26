#include <SPI.h>
#include <SD.h>
#include <Ethernet.h>
#include <LoRa.h>
#include <heltec.h>
#include <ArduinoHttpClient.h>
#include <ArduinoJson.h>

// ==================== PIN DEFINITIONS ====================

#define SPI_SCK   18
#define SPI_MISO  19
#define SPI_MOSI  23
#define TF_CS     32
#define ETH_CS    33
#define ETH_RST   14   // optional reset
#define ETH_INT   16   // optional interrupt
#define LORA_CS   18   // built‑in LoRa CS
#define LORA_RST  14
#define LORA_DIO0 26

// Ethernet MAC
byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};

// Firebase REST API (replace with your credentials)
const char* FIREBASE_PROJECT = "irriguage-lorawan";
const char* FIREBASE_API_KEY = "AIzaSyC6J7idqqdCfxYwoSNrA_IXh-DeVKCkez8";
const char* FIREBASE_EMAIL = "gateway@irriguage.com";
const char* FIREBASE_PASSWORD = "your_password";

// SD files
const char* logFile = "/data.csv";
const char* queueFile = "/queue.csv";

// ==================== GLOBALS ====================

EthernetClient ethClient;
HttpClient httpClient = HttpClient(ethClient);

struct LoRaPayload {
  uint8_t sensor_id;
  uint8_t moisture;
  uint16_t seq;
  int16_t battery;
};

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n[BOOT] Gateway");

  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);

  // Init LoRa
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(868E6)) {
    Serial.println("LoRa init failed");
  } else {
    LoRa.setSyncWord(0xF3);
    LoRa.setSpreadingFactor(12);
    LoRa.enableCrc();
    Serial.println("LoRa ready");
  }

  // Init SD
  if (!SD.begin(TF_CS)) {
    Serial.println("SD init failed");
  } else {
    Serial.println("SD ready");
    // create log files if missing
    if (!SD.exists(logFile)) {
      File f = SD.open(logFile, FILE_WRITE);
      if (f) { f.println("timestamp,sensor_id,moisture,seq,battery,sent"); f.close(); }
    }
    if (!SD.exists(queueFile)) {
      File f = SD.open(queueFile, FILE_WRITE);
      if (f) f.close();
    }
  }

  // Init Ethernet
  Ethernet.init(ETH_CS);
  Ethernet.begin(mac);
  int attempts = 0;
  while (Ethernet.localIP() == INADDR_NONE && attempts < 30) {
    delay(500);
    Ethernet.maintain();
    attempts++;
  }
  if (Ethernet.localIP() != INADDR_NONE) {
    Serial.print("Ethernet IP: ");
    Serial.println(Ethernet.localIP());
  } else {
    Serial.println("Ethernet failed");
  }

  Serial.println("Gateway ready");
}

// ==================== LOOP ====================

void loop() {
  // Check LoRa
  int packetSize = LoRa.parsePacket();
  if (packetSize == sizeof(LoRaPayload)) {
    LoRaPayload pkt;
    LoRa.readBytes((uint8_t*)&pkt, sizeof(pkt));
    Serial.println("Packet received");
    saveToSD(pkt);
    uploadToFirebase(pkt);
  }

  // Process queue every 30 seconds
  static unsigned long lastQueue = 0;
  if (millis() - lastQueue > 30000) {
    processQueue();
    lastQueue = millis();
  }
  delay(10);
}

// ==================== SD LOGGING ====================

void saveToSD(LoRaPayload pkt) {
  if (!SD.exists(logFile)) return;
  File f = SD.open(logFile, FILE_APPEND);
  if (!f) return;
  String line = String(millis()) + "," + String(pkt.sensor_id) + "," + String(pkt.moisture) + "," + String(pkt.seq) + "," + String(pkt.battery) + ",0\n";
  f.print(line);
  f.close();
  // also add to queue
  File q = SD.open(queueFile, FILE_APPEND);
  if (q) { q.print(line); q.close(); }
}

// ==================== FIREBASE UPLOAD ====================

bool uploadToFirebase(LoRaPayload pkt) {
  if (Ethernet.localIP() == INADDR_NONE) return false;
  String url = "https://firestore.googleapis.com/v1/projects/" + String(FIREBASE_PROJECT) + "/databases/(default)/documents/readings?key=" + String(FIREBASE_API_KEY);
  StaticJsonDocument<256> doc;
  doc["fields"]["sensor_id"]["integerValue"] = pkt.sensor_id;
  doc["fields"]["moisture"]["integerValue"] = pkt.moisture;
  doc["fields"]["seq"]["integerValue"] = pkt.seq;
  doc["fields"]["battery"]["integerValue"] = pkt.battery;
  doc["fields"]["timestamp"]["stringValue"] = String(millis());
  String body; serializeJson(doc, body);

  httpClient.post(url);
  httpClient.addHeader("Content-Type", "application/json");
  httpClient.print(body);
  int status = httpClient.responseStatusCode();
  if (status == 200) {
    Serial.println("Upload OK");
    return true;
  } else {
    Serial.print("Upload failed: ");
    Serial.println(status);
    return false;
  }
}

// ==================== QUEUE PROCESSING ====================

void processQueue() {
  // Simplified: for a real system, parse and mark sent.
  // We'll just clear the queue (demo only).
  if (SD.exists(queueFile)) SD.remove(queueFile);
}