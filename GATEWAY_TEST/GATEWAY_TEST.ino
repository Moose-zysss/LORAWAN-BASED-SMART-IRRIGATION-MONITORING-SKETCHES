#include <SPI.h>
#include <SD.h>
#include <Ethernet_Generic.h>

#define SPI_SCK   5
#define SPI_MOSI  6
#define SPI_MISO  7
#define W5500_CS  4
#define W5500_RST 3
#define SD_CS     21    

byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress ip(192, 168, 1, 177);
EthernetServer server(80);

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
  Serial.println("\n=== Combined W5500 + SD Test ===");

  // W5500 hardware reset
  pinMode(W5500_RST, OUTPUT);
  digitalWrite(W5500_RST, LOW);  delay(10);
  digitalWrite(W5500_RST, HIGH); delay(250);

  // Shared SPI bus
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  pinMode(W5500_CS, OUTPUT); digitalWrite(W5500_CS, HIGH);
  pinMode(SD_CS,   OUTPUT); digitalWrite(SD_CS,   HIGH);

  // Init W5500
  Ethernet.init(W5500_CS);
  delay(200);
  Serial.println(w5500Present() ? "W5500 OK" : "W5500 FAIL");

  // Init SD
  if (SD.begin(SD_CS, SPI, 4000000)) {
    Serial.println("SD OK");
  } else {
    Serial.println("SD FAIL");
  }

  // Start Ethernet
  if (Ethernet.begin(mac) == 0) Ethernet.begin(mac, ip);
  delay(500);
  Serial.print("Ethernet IP: "); Serial.println(Ethernet.localIP());
  server.begin();
}

void loop() {
  EthernetClient client = server.available();
  if (client) {
    boolean blank = true;
    while (client.connected()) {
      if (client.available()) {
        char c = client.read();
        if (c == '\n' && blank) {
          client.println("HTTP/1.1 200 OK");
          client.println("Content-Type: text/html");
          client.println("Connection: close\r\n");
          client.println("<h1>Gateway Online</h1>");
          break;
        }
        blank = (c == '\n') ? true : (c != '\r' ? false : blank);
      }
    }
    delay(1); client.stop();
  }
  Ethernet.maintain();
}