#include <heltec.h>
#include <WiFi.h>
#include <esp_now.h>

// ===== DATA STRUCTURE =====
typedef struct {
  int sensor_id;
  int raw_adc;
  int battery_mv;
  unsigned int seq_num;
} SensorData;

SensorData receivedData;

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

void updateDisplay() {
  Heltec.display->clear();
  Heltec.display->setTextAlignment(TEXT_ALIGN_LEFT);

  // ----- HEADER -----
  Heltec.display->setFont(ArialMT_Plain_16);
  Heltec.display->drawString(0, 0, "Soil Monitor");
  Heltec.display->drawHorizontalLine(0, 16, 128);

  // ----- SENSOR ROWS -----
  Heltec.display->setFont(ArialMT_Plain_10);
  int yStart = 22;
  int lineHeight = 14;

  for (int id = 1; id <= 3; id++) {
    int y = yStart + (id - 1) * lineHeight;

    // Sensor label
    Heltec.display->drawString(0, y, "S" + String(id));

    if (sensors[id].received) {
      // Moisture percentage
      Heltec.display->drawString(18, y, String(sensors[id].moisture) + "%");
      // Sequence number
      Heltec.display->drawString(70, y, "Seq:" + String(sensors[id].seq_num));
    } else {
      Heltec.display->drawString(18, y, "--%");
      Heltec.display->drawString(70, y, "Seq:--");
    }
  }

  Heltec.display->display();
}

// ===== ESP-NOW CALLBACK =====
void onDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  if (len != sizeof(receivedData)) {
    Serial.printf("Packet size mismatch: expected %d, got %d\n", sizeof(receivedData), len);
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

  Serial.println("\n========== ESP-NOW RECEIVED ==========");
  Serial.printf("From MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                info->src_addr[0], info->src_addr[1], info->src_addr[2],
                info->src_addr[3], info->src_addr[4], info->src_addr[5]);
  Serial.printf("Sensor ID   : %d\n", id);
  Serial.printf("Raw ADC     : %d\n", receivedData.raw_adc);
  Serial.printf("Moisture    : %d %%\n", moisture);
  Serial.printf("Seq number  : %u\n", receivedData.seq_num);
  Serial.println("======================================\n");

  updateDisplay();
}

// ===== SETUP =====
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] Soil Monitor Receiver");

  // Initialize Heltec board (Display ON, LoRa OFF, Serial ON, PABOOST ON)
  Heltec.begin(true, false, true, true, 868E6);
  Heltec.display->flipScreenVertically();
  Heltec.display->clear();
  Heltec.display->drawString(0, 0, "Starting...");
  Heltec.display->display();

  for (int i = 1; i <= 3; i++) {
    sensors[i].received = false;
  }

  WiFi.mode(WIFI_STA);
  Serial.print("Receiver MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    Heltec.display->clear();
    Heltec.display->drawString(0, 0, "ESP-NOW Error");
    Heltec.display->display();
    ESP.restart();
  }
  esp_now_register_recv_cb(onDataRecv);

  Serial.println("Listening for sensor data...");
  updateDisplay();
}

void loop() {
  delay(1000);
}