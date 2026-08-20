#include <heltec.h>
#include <LoRa.h>

#define LORA_FREQUENCY   868E6
#define LORA_SYNC_WORD   0xF3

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

// ===== OLED Display =====
void updateDisplay() {
  Heltec.display->clear();
  Heltec.display->setTextAlignment(TEXT_ALIGN_LEFT);
  Heltec.display->setFont(ArialMT_Plain_16);
  Heltec.display->drawString(0, 0, "Remote");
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

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] Remote LoRa Receiver");

  // Initialize display and LoRa
  Heltec.begin(true /*Display*/, true /*LoRa*/, true /*Serial*/, true /*PABOOST*/, LORA_FREQUENCY);
  Heltec.display->flipScreenVertically();
  Heltec.display->clear();
  Heltec.display->drawString(0, 0, "Remote");
  Heltec.display->display();

  // Configure LoRa
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(12);
  LoRa.enableCrc();

  Serial.println("LoRa receiver ready");
  // Initialize payload to "no data"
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