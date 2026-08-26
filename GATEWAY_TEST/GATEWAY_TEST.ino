#include <SPI.h>
#include <SD.h>
#include <Ethernet.h>
#include <heltec.h>

// ==================== PIN DEFINITIONS ====================

#define SD_CS_PIN        4
#define ETH_CS_PIN       15

// Ethernet MAC address
byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};

// ==================== DISPLAY VARIABLES ====================

String displayLine1 = "Heltec Test";
String displayLine2 = "Starting...";
String displayLine3 = "";
String displayLine4 = "";

// ==================== DISPLAY FUNCTIONS ====================

void updateDisplay() {
  Heltec.display->clear();
  Heltec.display->setTextAlignment(TEXT_ALIGN_LEFT);
  Heltec.display->setFont(ArialMT_Plain_10);
  Heltec.display->drawString(0, 0, displayLine1);
  Heltec.display->drawString(0, 12, displayLine2);
  Heltec.display->drawString(0, 24, displayLine3);
  Heltec.display->drawString(0, 36, displayLine4);
  Heltec.display->display();
}

void setDisplayLine(int line, String text) {
  switch(line) {
    case 1: displayLine1 = text; break;
    case 2: displayLine2 = text; break;
    case 3: displayLine3 = text; break;
    case 4: displayLine4 = text; break;
  }
  updateDisplay();
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  delay(2000);

  // ========== Initialise Heltec (Display ONLY, no LoRa) ==========
  // Heltec.begin(DisplayEnable, LoRaEnable, SerialEnable, PABOOST, Frequency)
  Heltec.begin(true /*Display*/, false /*LoRa*/, true /*Serial*/, false /*PABOOST*/, 0);

  // Customise display
  Heltec.display->flipScreenVertically();
  Heltec.display->clear();
  Heltec.display->setTextAlignment(TEXT_ALIGN_LEFT);
  Heltec.display->setFont(ArialMT_Plain_10);

  displayLine1 = "=== TEST SUITE ===";
  displayLine2 = "SD + Ethernet only";
  displayLine3 = "Starting...";
  displayLine4 = "";
  updateDisplay();

  Serial.println("\n\n===== HELTEC V2 TEST SUITE (SD + Ethernet) =====");
  Serial.println("Testing SD Card and Ethernet only\n");

  SPI.begin();

  // 1. TEST SD Card
  testSD();

  // 2. TEST Ethernet
  testEthernet();

  setDisplayLine(3, "=== DONE ===");
  Serial.println("\n===== TEST COMPLETE =====");
}

void loop() {
  // All tests run once
  delay(10000);
}

// ==================== TEST FUNCTIONS ====================

void testSD() {
  setDisplayLine(2, "SD: testing...");
  Serial.print("Testing SD Card... ");

  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("FAILED");
    setDisplayLine(2, "SD: FAIL");
    setDisplayLine(3, "Check CS=4");
    return;
  }

  File testFile = SD.open("/test.txt", FILE_WRITE);
  if (!testFile) {
    Serial.println("FAILED (write)");
    setDisplayLine(2, "SD: FAIL (write)");
    return;
  }
  testFile.println("SD test OK");
  testFile.close();

  testFile = SD.open("/test.txt");
  if (!testFile) {
    Serial.println("FAILED (read)");
    setDisplayLine(2, "SD: FAIL (read)");
    return;
  }
  testFile.close();
  SD.remove("/test.txt");

  Serial.println("PASS");
  setDisplayLine(2, "SD: PASS");
  setDisplayLine(3, "");
}

void testEthernet() {
  setDisplayLine(2, "ETH: testing...");
  Serial.print("Testing Ethernet (W5500)... ");

  Ethernet.init(ETH_CS_PIN);
  Ethernet.begin(mac);

  int attempts = 0;
  while (Ethernet.localIP() == INADDR_NONE && attempts < 30) {
    delay(500);
    Ethernet.maintain();
    attempts++;
  }

  if (Ethernet.localIP() == INADDR_NONE) {
    Serial.println("FAILED (no IP)");
    setDisplayLine(2, "ETH: FAIL");
    setDisplayLine(3, "No IP");
    return;
  }

  Serial.println("PASS");
  setDisplayLine(2, "ETH: PASS");
  setDisplayLine(3, "IP: " + Ethernet.localIP().toString());

  // Test internet connectivity (optional)
  Serial.print("  -> Internet: ");
  EthernetClient ethClient;
  if (ethClient.connect("www.google.com", 80)) {
    ethClient.println("GET / HTTP/1.1");
    ethClient.println("Host: www.google.com");
    ethClient.println("Connection: close");
    ethClient.println();
    unsigned long timeout = millis() + 5000;
    bool gotResponse = false;
    while (ethClient.connected() && millis() < timeout) {
      if (ethClient.available()) {
        String response = ethClient.readStringUntil('\n');
        if (response.startsWith("HTTP/1.1 200") || response.startsWith("HTTP/1.0 200")) {
          gotResponse = true;
          break;
        }
      }
    }
    ethClient.stop();
    if (gotResponse) {
      Serial.println("PASS");
      setDisplayLine(4, "Internet: OK");
    } else {
      Serial.println("FAIL (no HTTP)");
      setDisplayLine(4, "Internet: FAIL");
    }
  } else {
    Serial.println("FAIL (connect)");
    setDisplayLine(4, "Internet: FAIL");
  }
}