#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define MOISTURE_PIN     0
#define SENSOR_ID        2          // unique ID for this sensor node
#define SEND_INTERVAL_MS 5000       // 5 seconds (real‑time)

// Receiver MAC address (your Heltec LoRa32)
uint8_t receiverMac[] = {0x88, 0x13, 0xBF, 0xFD, 0x44, 0x98};   // CHANGE THIS!

// Data structure – only raw ADC, no percentage
typedef struct {
  int sensor_id;
  int raw_adc;
  int battery_mv;      // optional, set -1 if not used
  unsigned int seq_num;
} SensorData;

SensorData myData;
unsigned int sequence = 0;

void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  Serial.print("Send status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  analogReadResolution(12);

  WiFi.mode(WIFI_STA);
  esp_wifi_set_max_tx_power(84);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    ESP.restart();
  }
  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Peer add failed");
    ESP.restart();
  }
}

void loop() {
  myData.sensor_id = SENSOR_ID;
  myData.raw_adc = analogRead(MOISTURE_PIN);
  myData.battery_mv = -1;    // not measured
  myData.seq_num = sequence++;

  Serial.print("Sensor "); Serial.print(SENSOR_ID);
  Serial.print(" raw ADC: "); Serial.println(myData.raw_adc);

  esp_now_send(receiverMac, (uint8_t*)&myData, sizeof(myData));
  delay(SEND_INTERVAL_MS);
}