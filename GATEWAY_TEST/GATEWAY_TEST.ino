#include <SPI.h>
#include <SD.h>

#define EXT_CS  32
#define SCK     14
#define MISO    12
#define MOSI    13

void setup() {
  Serial.begin(115200);
  SPI.begin(SCK, MISO, MOSI);
  if (SD.begin(EXT_CS, SPI, 4000000)) {
    Serial.println("✅ External module works!");
  } else {
    Serial.println("❌ Still fails – try another card.");
  }
}

void loop() {}