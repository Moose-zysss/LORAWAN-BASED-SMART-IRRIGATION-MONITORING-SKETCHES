#include <heltec.h>
#include <LoRa.h>
#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

#define DEVICE_SERIAL "IRR-12345"   // 👈 match the serial entered in the app

// ========== WIFI CREDENTIALS ==========
#define WIFI_SSID "Starlink_5GHz"
#define WIFI_PASSWORD "QwerTy123!"

// ========== FIREBASE CONFIG ==========
#define FIREBASE_PROJECT_ID "irriguage-lorawan"
#define FIREBASE_API_KEY "AIzaSyC6J7idqqdCfxYwoSNrA_IXh-DeVKCkez8"

// Email/Password user (create in Firebase Console)
#define FIREBASE_USER_EMAIL "abadinesmoosiest@gmail.com"
#define FIREBASE_USER_PASSWORD "QwerTy123"

// Firestore database ID (default is "(default)")
#define FIREBASE_DATABASE_ID "(default)"

// ========== LORA SETTINGS ==========
#define LORA_FREQUENCY   868E6
#define LORA_SYNC_WORD   0xF3

// ===== LoRa Payload =====
struct LoRaPayload {
  uint8_t sensor1_moisture;
  uint8_t sensor2_moisture;
  uint8_t sensor3_moisture;
  uint16_t sensor1_seq;
  uint16_t sensor2_seq;
  uint16_t sensor3_seq;
};

LoRaPayload receivedPayload;

// ===== Firebase objects =====
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// ===== OLED Display =====
void updateDisplay() {
  Heltec.display->clear();
  Heltec.display->setTextAlignment(TEXT_ALIGN_LEFT);
  Heltec.display->setFont(ArialMT_Plain_16);
  Heltec.display->drawString(0, 0, "Gateway");
  Heltec.display->drawHorizontalLine(0, 16, 128);

  Heltec.display->setFont(ArialMT_Plain_10);
  int yStart = 22;
  int lineHeight = 14;

  // Sensor 1
  Heltec.display->drawString(0, yStart, "S1");
  if (receivedPayload.sensor1_moisture != 0xFF) {
    Heltec.display->drawString(18, yStart, String(receivedPayload.sensor1_moisture) + "%");
    Heltec.display->drawString(70, yStart, "Seq:" + String(receivedPayload.sensor1_seq));
  } else {
    Heltec.display->drawString(18, yStart, "--%");
    Heltec.display->drawString(70, yStart, "Seq:--");
  }

  // Sensor 2
  Heltec.display->drawString(0, yStart + lineHeight, "S2");
  if (receivedPayload.sensor2_moisture != 0xFF) {
    Heltec.display->drawString(18, yStart + lineHeight, String(receivedPayload.sensor2_moisture) + "%");
    Heltec.display->drawString(70, yStart + lineHeight, "Seq:" + String(receivedPayload.sensor2_seq));
  } else {
    Heltec.display->drawString(18, yStart + lineHeight, "--%");
    Heltec.display->drawString(70, yStart + lineHeight, "Seq:--");
  }

  // Sensor 3
  Heltec.display->drawString(0, yStart + 2*lineHeight, "S3");
  if (receivedPayload.sensor3_moisture != 0xFF) {
    Heltec.display->drawString(18, yStart + 2*lineHeight, String(receivedPayload.sensor3_moisture) + "%");
    Heltec.display->drawString(70, yStart + 2*lineHeight, "Seq:" + String(receivedPayload.sensor3_seq));
  } else {
    Heltec.display->drawString(18, yStart + 2*lineHeight, "--%");
    Heltec.display->drawString(70, yStart + 2*lineHeight, "Seq:--");
  }

  Heltec.display->display();
}

// ===== FIREBASE UPLOAD =====
void uploadToFirebase() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi not connected – skip upload");
    return;
  }
  if (!Firebase.ready()) {
    Serial.println("Firebase not ready – skip upload");
    return;
  }

  // Build JSON content as a String (Firestore format)
  String content = "{";
  content += "\"fields\": {";
  content += "\"sensor1_moisture\": {\"integerValue\": " + String(receivedPayload.sensor1_moisture) + "},";
  content += "\"sensor2_moisture\": {\"integerValue\": " + String(receivedPayload.sensor2_moisture) + "},";
  content += "\"sensor3_moisture\": {\"integerValue\": " + String(receivedPayload.sensor3_moisture) + "},";
  content += "\"sensor1_seq\": {\"integerValue\": " + String(receivedPayload.sensor1_seq) + "},";
  content += "\"sensor2_seq\": {\"integerValue\": " + String(receivedPayload.sensor2_seq) + "},";
  content += "\"sensor3_seq\": {\"integerValue\": " + String(receivedPayload.sensor3_seq) + "},";
  content += "\"timestamp\": {\"stringValue\": \"" + String(millis()) + "\"}";
  content += "} }";

  String updateMask = "sensor1_moisture,sensor2_moisture,sensor3_moisture,sensor1_seq,sensor2_seq,sensor3_seq,timestamp";
  String documentPath = "sensors/" + String(DEVICE_SERIAL);

  Serial.print("Uploading to Firestore... ");
  if (Firebase.Firestore.patchDocument(&fbdo, FIREBASE_PROJECT_ID, FIREBASE_DATABASE_ID, documentPath, content, updateMask)) {
    Serial.println("OK");
  } else {
    Serial.println("FAILED: " + fbdo.errorReason());
  }
}

// ===== WIFI SETUP =====
void connectWiFi() {
  Serial.print("Connecting to WiFi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected, IP: " + WiFi.localIP().toString());
  } else {
    Serial.println("\nWiFi connection failed");
  }
}

// ===== FIREBASE AUTH (Email/Password) =====
void setupFirebase() {
  config.api_key = FIREBASE_API_KEY;
  auth.user.email = FIREBASE_USER_EMAIL;
  auth.user.password = FIREBASE_USER_PASSWORD;
  config.token_status_callback = tokenStatusCallback; // from TokenHelper

  Firebase.begin(&config, &auth);
  Serial.print("Authenticating Firebase... ");
  int attempts = 0;
  while (!Firebase.ready() && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  if (Firebase.ready()) {
    Serial.println(" OK");
  } else {
    Serial.println(" FAILED");
  }
}

// ===== SETUP =====
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] LoRa Gateway with Firebase");

  // 1. Initialize Display and LoRa
  Heltec.begin(true /*Display*/, true /*LoRa*/, true /*Serial*/, true /*PABOOST*/, LORA_FREQUENCY);
  Heltec.display->flipScreenVertically();
  Heltec.display->clear();
  Heltec.display->drawString(0, 0, "Gateway");
  Heltec.display->display();

  // 2. Configure LoRa
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(12);
  LoRa.enableCrc();

  // 3. Connect WiFi
  connectWiFi();

  // 4. Setup Firebase
  setupFirebase();

  // 5. Initialize payload
  receivedPayload.sensor1_moisture = 0xFF;
  receivedPayload.sensor2_moisture = 0xFF;
  receivedPayload.sensor3_moisture = 0xFF;
  updateDisplay();

  Serial.println("Gateway ready");
}

// ===== LOOP =====
void loop() {
  int packetSize = LoRa.parsePacket();
  if (packetSize == sizeof(receivedPayload)) {
    LoRa.readBytes((uint8_t*)&receivedPayload, sizeof(receivedPayload));
    Serial.println("LoRa packet received");
    updateDisplay();

    // Upload to Firebase
    uploadToFirebase();
  }
  delay(10);
}