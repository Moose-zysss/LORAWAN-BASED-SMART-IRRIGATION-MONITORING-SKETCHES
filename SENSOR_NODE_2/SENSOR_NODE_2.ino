#include <heltec.h>
#include <WiFi.h>
#include <esp_now.h>
#include <LoRa.h>

// ===== LoRa Configuration =====
#define LORA_FREQUENCY   868E6   // Match your region
#define LORA_SYNC_WORD   0xF3

// ===== ESP-NOW Data Structure =====
typedef struct {
  int sensor_id;
  int raw_adc;
  int battery_mv;
  unsigned int seq_num;
} SensorData;

SensorData receivedData;

// ===== Sensor Storage =====
struct SensorInfo {
  int moisture;
  unsigned int seq_num;
  bool received;
};
SensorInfo sensors[4]; // indices 1..3

const int DRY_VALUE = 2600;
const int WET_VALUE = 1800;

int rawToMoisturePercent(int raw) {
  int percent = map(raw, DRY_VALUE, WET_VALUE, 0, 100);
  return constrain(percent, 0, 100);
}

// ===== LoRa Payload (all 3 sensors) =====
struct LoRaPayload {
  uint8_t sensor1_moisture;
  uint8_t sensor2_moisture;
  uint8_t sensor3_moisture;
  uint16_t sensor1_seq;
  uint16_t sensor2_seq;
  uint16_t sensor3_seq;
};

LoRaPayload loraPayload;
bool loraSendPending = false;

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
  for (int id = 1; id <= 3; id++) {
    int y = yStart + (id - 1) * lineHeight;
    Heltec.display->drawString(0, y, "S" + String(id));
    if (sensors[id].received) {
      Heltec.display->drawString(18, y, String(sensors[id].moisture) + "%");
      Heltec.display->drawString(70, y, "Seq:" + String(sensors[id].seq_num));
    } else {
      Heltec.display->drawString(18, y, "--%");
      Heltec.display->drawString(70, y, "Seq:--");
    }
  }
  Heltec.display->display();
}

// ===== ESP-NOW Callback =====
void onDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  if (len != sizeof(receivedData)) {
    Serial.printf("Packet size mismatch\n");
    return;
  }
  memcpy(&receivedData, incomingData, sizeof(receivedData));

  int id = receivedData.sensor_id;
  if (id < 1 || id > 3) {
    Serial.printf("Ignoring unknown sensor ID: %d\n", id);
    return;
  }

  int moisture = rawToMoisturePercent(receivedData.raw_adc);
  sensors[id].moisture = moisture;
  sensors[id].seq_num = receivedData.seq_num;
  sensors[id].received = true;

  // Build LoRa payload with latest data for all sensors
  loraPayload.sensor1_moisture = sensors[1].received ? sensors[1].moisture : 0xFF;
  loraPayload.sensor2_moisture = sensors[2].received ? sensors[2].moisture : 0xFF;
  loraPayload.sensor3_moisture = sensors[3].received ? sensors[3].moisture : 0xFF;
  loraPayload.sensor1_seq = sensors[1].received ? sensors[1].seq_num : 0;
  loraPayload.sensor2_seq = sensors[2].received ? sensors[2].seq_num : 0;
  loraPayload.sensor3_seq = sensors[3].received ? sensors[3].seq_num : 0;

  loraSendPending = true;
  updateDisplay();
}

// ===== Send LoRa Packet =====
void sendLoRaPacket() {
  LoRa.beginPacket();
  LoRa.write((uint8_t*)&loraPayload, sizeof(loraPayload));
  LoRa.endPacket();
  Serial.println("LoRa packet sent");
  loraSendPending = false;
}

// ===== SETUP =====
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] Gateway - ESP-NOW to LoRa");

  // ---- Display ----
  Heltec.begin(true /*Display*/, false /*LoRa*/, true /*Serial*/, true /*PABOOST*/, LORA_FREQUENCY);
  Heltec.display->flipScreenVertically();
  Heltec.display->clear();
  Heltec.display->drawString(0, 0, "Gateway Init");
  Heltec.display->display();

  // ---- ESP-NOW ----
  WiFi.mode(WIFI_STA);
  Serial.print("Gateway MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    Heltec.display->clear();
    Heltec.display->drawString(0, 0, "ESP-NOW Error");
    Heltec.display->display();
    ESP.restart();
  }
  esp_now_register_recv_cb(onDataRecv);

  // ---- LoRa (manual init) ----
  SPI.begin(5, 19, 27, 18);
  LoRa.setPins(18, 14, 26);
  if (!LoRa.begin(LORA_FREQUENCY, true)) {   // FIXED: added PA_BOOST parameter
    Serial.println("LoRa init failed");
    Heltec.display->clear();
    Heltec.display->drawString(0, 0, "LoRa Error");
    Heltec.display->display();
    while (1);
  }
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(12);
  LoRa.enableCrc();
  Serial.println("LoRa ready");

  for (int i = 1; i <= 3; i++) sensors[i].received = false;

  updateDisplay();
  Serial.println("Gateway ready");
}

void loop() {
  if (loraSendPending) {
    sendLoRaPacket();
    delay(50);
  }
  delay(10);
}