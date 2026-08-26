#include <WiFi.h>
#include <Ethernet.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

#define W5500_CS 32

#define FIREBASE_HOST "https://irriguage-lorawan-default-rtdb.firebaseio.com/"
#define FIREBASE_AUTH "D3V0fv7s18pDRQcz2GibAj1QHIcOX3tjxOfP4W76"

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
EthernetClient ethClient;
byte mac[6];
bool firebaseReady = false;

bool initEthernet() {
  SPI.begin(5, 19, 27, 18);
  Ethernet.init(W5500_CS);
  WiFi.mode(WIFI_STA);
  WiFi.macAddress(mac);
  mac[5] += 1;

  Serial.print("Ethernet DHCP...");
  if (Ethernet.begin(mac) == 0) {
    Serial.println(" Failed");
    return false;
  }
  unsigned long start = millis();
  while ((uint32_t)Ethernet.localIP() == INADDR_NONE && millis() - start < 10000) {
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

void initFirebase() {
  config.host = FIREBASE_HOST;
  config.signer.tokens.legacy_token = FIREBASE_AUTH;
  Firebase.begin(&config, &auth);
  fbdo.setClient(&ethClient);   // THIS WORKS in v4+
  firebaseReady = true;
  Serial.println("Firebase ready (Ethernet)");
}

void sendTest() {
  if (!firebaseReady) return;
  FirebaseJson json;
  json.set("message", "Hello from Heltec via Ethernet");
  json.set("timestamp", millis());
  json.set("value", random(0, 100));

  Serial.print("Sending test... ");
  if (Firebase.RTDB.setJSON(&fbdo, "/test/eth", &json)) {
    Serial.println("✅ OK");
  } else {
    Serial.printf("❌ Failed: %s\n", fbdo.errorReason().c_str());
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[FIREBASE TEST]");
  if (!initEthernet()) { while (1); }
  initFirebase();
  delay(1000);
  sendTest();
  Serial.println("Type 's' to send another test.");
}

void loop() {
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 's' || c == 'S') sendTest();
  }
  delay(10);
}