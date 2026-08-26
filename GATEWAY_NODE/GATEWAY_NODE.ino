// =============================================
// Use standard LoRa library + Heltec display (without heltec.h)
// =============================================

#include <Wire.h>                // I2C for OLED
#include <SSD1306Wire.h>         // Heltec's display driver
#include <OLEDDisplay.h>         // Heltec's display base
#include <LoRa.h>                // Standard LoRa library (Sandeep Mistry)

// ===== LoRa Configuration =====
#define LORA_FREQUENCY   868E6
#define LORA_SYNC_WORD   0xF3

// Heltec WiFi LoRa 32 (V2) pinout
#define LORA_SS   18
#define LORA_RST  14
#define LORA_DIO0 26

// OLED I2C pins (Heltec V2)
#define OLED_SDA  21
#define OLED_SCL  22
#define OLED_ADDR 0x3C

// ===== Display object =====
SSD1306Wire display(OLED_ADDR, OLED_SDA, OLED_SCL);

// ===== LoRa Payload (must match gateway) =====
struct LoRaPayload {
  uint8_t sensor1_moisture;
  uint8_t sensor2_moisture;
  uint8_t sensor3_moisture;
  uint16_t sensor1_seq;
  uint16_t sensor2_seq;
  uint16_t sensor3_seq;
};

LoRaPayload receivedPayload;

// ===== OLED Display update =====
void updateDisplay() {
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_16);
  display.drawString(0, 0, "Remote");
  display.drawHorizontalLine(0, 16, 128);

  display.setFont(ArialMT_Plain_10);
  int yStart = 22;
  int lineHeight = 14;

  // Sensor 1
  display.drawString(0, yStart, "S1");
  if (receivedPayload.sensor1_moisture != 0xFF) {
    display.drawString(18, yStart, String(receivedPayload.sensor1_moisture) + "%");
    display.drawString(70, yStart, "Seq:" + String(receivedPayload.sensor1_seq));
  } else {
    display.drawString(18, yStart, "--%");
    display.drawString(70, yStart, "Seq:--");
  }

  // Sensor 2
  display.drawString(0, yStart + lineHeight, "S2");
  if (receivedPayload.sensor2_moisture != 0xFF) {
    display.drawString(18, yStart + lineHeight, String(receivedPayload.sensor2_moisture) + "%");
    display.drawString(70, yStart + lineHeight, "Seq:" + String(receivedPayload.sensor2_seq));
  } else {
    display.drawString(18, yStart + lineHeight, "--%");
    display.drawString(70, yStart + lineHeight, "Seq:--");
  }

  // Sensor 3
  display.drawString(0, yStart + 2*lineHeight, "S3");
  if (receivedPayload.sensor3_moisture != 0xFF) {
    display.drawString(18, yStart + 2*lineHeight, String(receivedPayload.sensor3_moisture) + "%");
    display.drawString(70, yStart + 2*lineHeight, "Seq:" + String(receivedPayload.sensor3_seq));
  } else {
    display.drawString(18, yStart + 2*lineHeight, "--%");
    display.drawString(70, yStart + 2*lineHeight, "Seq:--");
  }

  display.display();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] Remote LoRa Receiver");

  // ----- Initialise OLED (no Heltec.begin) -----
  display.init();
  display.flipScreenVertically();
  display.clear();
  display.drawString(0, 0, "Remote");
  display.display();

  // ----- Initialise LoRa with standard library -----
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQUENCY)) {
    Serial.println("LoRa init failed!");
    while (1);
  }
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(12);
  LoRa.enableCrc();

  Serial.println("LoRa receiver ready");

  // Set initial "no data" state
  receivedPayload.sensor1_moisture = 0xFF;
  receivedPayload.sensor2_moisture = 0xFF;
  receivedPayload.sensor3_moisture = 0xFF;
  updateDisplay();
}

void loop() {
  int packetSize = LoRa.parsePacket();
  if (packetSize == sizeof(receivedPayload)) {
    LoRa.readBytes((uint8_t*)&receivedPayload, sizeof(receivedPayload));
    Serial.println("LoRa packet received");
    updateDisplay();
  }
  delay(10);
}