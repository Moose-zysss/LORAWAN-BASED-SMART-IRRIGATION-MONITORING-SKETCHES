#include <SPI.h>
#include <Ethernet_Generic.h>

// ---- SAFE pins for Heltec WiFi LoRa 32 V4.3 ----
#define W5500_SCK   5
#define W5500_MOSI  6
#define W5500_MISO  7
#define W5500_CS    4
#define W5500_RST   3

// ---- Network config ----
byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress staticIP(192, 168, 1, 177);   // Fallback if DHCP fails
IPAddress gateway (192, 168, 1, 1);
IPAddress subnet  (255, 255, 255, 0);

EthernetServer server(80);

// Quick SPI sanity check before initializing the library
bool w5500Present() {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(W5500_CS, LOW);
  SPI.transfer(0x00); SPI.transfer(0x39); SPI.transfer(0x00);
  byte v = SPI.transfer(0x00);
  digitalWrite(W5500_CS, HIGH);
  SPI.endTransaction();
  return (v == 0x04);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== W5500 Ethernet Test ===");

  // ---- Hardware reset ----
  pinMode(W5500_RST, OUTPUT);
  digitalWrite(W5500_RST, LOW);
  delay(10);
  digitalWrite(W5500_RST, HIGH);
  delay(250);

  // ---- SPI + Ethernet init ----
  SPI.begin(W5500_SCK, W5500_MISO, W5500_MOSI);
  pinMode(W5500_CS, OUTPUT);
  digitalWrite(W5500_CS, HIGH);
  Ethernet.init(W5500_CS);
  delay(200);

  if (!w5500Present()) {
    Serial.println("ERROR: W5500 not detected on SPI.");
    return;
  }
  Serial.println("W5500 detected (VERSIONR = 0x04)");

  // ---- DHCP with fallback to static ----
  Serial.println("Attempting DHCP...");
  if (Ethernet.begin(mac) == 0) {
    Serial.println("DHCP failed -> using static IP");
    Ethernet.begin(mac, staticIP, gateway, gateway, subnet);
  }
  delay(500);

  if (Ethernet.hardwareStatus() == EthernetNoHardware) {
    Serial.println("ERROR: Ethernet hardware not found.");
    return;
  }
  if (Ethernet.linkStatus() == LinkOFF) {
    Serial.println("WARNING: Ethernet cable not connected.");
  }

  // ---- Print config ----
  Serial.print("IP:      "); Serial.println(Ethernet.localIP());
  Serial.print("Subnet:  "); Serial.println(Ethernet.subnetMask());
  Serial.print("Gateway: "); Serial.println(Ethernet.gatewayIP());
  Serial.print("DNS:     "); Serial.println(Ethernet.dnsServerIP());

  server.begin();
  Serial.println("HTTP server started on port 80");
  Serial.print("Open in browser: http://");
  Serial.println(Ethernet.localIP());
}

void loop() {
  EthernetClient client = server.available();
  if (client) {
    Serial.println("Client connected");
    bool currentLineIsBlank = true;
    while (client.connected()) {
      if (client.available()) {
        char c = client.read();
        Serial.write(c);
        if (c == '\n' && currentLineIsBlank) {
          client.println("HTTP/1.1 200 OK");
          client.println("Content-Type: text/html");
          client.println("Connection: close");
          client.println();
          client.println("<!DOCTYPE html><html><body>");
          client.println("<h1>Heltec V4.3 + W5500 OK</h1>");
          client.println("<p>Ethernet is working over SPI.</p>");
          client.println("</body></html>");
          break;
        }
        currentLineIsBlank = (c == '\n') ? true : (c != '\r' ? false : currentLineIsBlank);
      }
    }
    delay(1);
    client.stop();
    Serial.println("Client disconnected");
  }

  // Keep DHCP lease alive
  Ethernet.maintain();
}