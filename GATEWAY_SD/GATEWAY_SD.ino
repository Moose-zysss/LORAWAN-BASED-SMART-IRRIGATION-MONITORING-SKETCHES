#include <SPI.h>
#include <SD.h>

#define SD_SCK   5
#define SD_MOSI  6
#define SD_MISO  7
#define SD_CS    21

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== SD Card Test (Heltec V4.3) ===");

  // Init shared SPI bus
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI);
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);

  // Mount SD card
  Serial.println("Mounting SD card...");
  if (!SD.begin(SD_CS, SPI, 4000000)) {   // 4 MHz for reliability
    Serial.println("SD mount FAILED.");
    Serial.println("Check: wiring, CS pin, card format (FAT16/FAT32), power.");
    return;
  }
  Serial.println("SD mounted successfully.");

  // Card info
  uint8_t type = SD.cardType();
  if (type == CARD_NONE) {
    Serial.println("No SD card attached.");
    return;
  }
  Serial.print("Card type: ");
  switch (type) {
    case CARD_MMC:  Serial.println("MMC");  break;
    case CARD_SD:   Serial.println("SDSC"); break;
    case CARD_SDHC: Serial.println("SDHC"); break;
    default:        Serial.println("UNKNOWN"); break;
  }
  Serial.printf("Card size: %llu MB\n", SD.cardSize() / (1024 * 1024));
  Serial.printf("Total space: %llu MB\n", SD.totalBytes() / (1024 * 1024));
  Serial.printf("Used space:  %llu MB\n", SD.usedBytes() / (1024 * 1024));

  // ---- Write test ----
  Serial.println("\nWriting /test.txt ...");
  File f = SD.open("/test.txt", FILE_WRITE);
  if (f) {
    f.println("Hello from Heltec V4.3 SD test!");
    f.printf("Uptime: %lu ms\n", millis());
    f.close();
    Serial.println("Write OK.");
  } else {
    Serial.println("Write FAILED.");
    return;
  }

  // ---- Read test ----
  Serial.println("\nReading /test.txt ...");
  f = SD.open("/test.txt");
  if (f) {
    Serial.println("--- file content ---");
    while (f.available()) Serial.write(f.read());
    Serial.println("--- end ---");
    f.close();
  } else {
    Serial.println("Read FAILED.");
    return;
  }

  // ---- List root directory ----
  Serial.println("\nListing root directory:");
  File root = SD.open("/");
  if (root) {
    File entry = root.openNextFile();
    while (entry) {
      Serial.printf("  %-20s %u bytes\n", entry.name(), entry.size());
      entry = root.openNextFile();
    }
    root.close();
  }

  Serial.println("\nSD test complete.");
}

void loop() {}