#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>

// ------------------- CONFIGURATION -------------------
#define MOISTURE_PIN     0
#define SENSOR_ID        3          // unique ID for this sensor node
#define WAKEUP_INTERVAL  15         // seconds (1 minute)

// Blue LED (built‑in on many ESP32 boards, adjust pin for your board)
#define LED_PIN          8          // for ESP32-C3 Super Mini, often GPIO8 – change if needed
#define LED_ON           HIGH       // active HIGH (most boards)
#define LED_OFF          LOW

// Receiver MAC address (your Heltec LoRa32)
uint8_t receiverMac[] = {0x10, 0xBD, 0xA3, 0x5B, 0x02, 0x30};   // CHANGE THIS!
// -----------------------------------------------------

// Data structure sent over ESP‑NOW
typedef struct {
  int sensor_id;
  int raw_adc;
  int battery_mv;      // -1 if not used
  unsigned int seq_num;
} SensorData;

SensorData myData;

// RTC memory keeps sequence number across deep‑sleep cycles
RTC_DATA_ATTR unsigned int sequence = 0;

// Flags for send status (volatile because used in callback)
volatile bool sendDone = false;
volatile bool sendSuccess = false;

// ESP‑NOW send callback
void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  sendDone = true;
  sendSuccess = (status == ESP_NOW_SEND_SUCCESS);
  // We no longer toggle the LED here – it's controlled by awake/sleep state.
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Configure built‑in LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);   // start off

  // *** TURN LED ON – we are awake ***
  digitalWrite(LED_PIN, LED_ON);
  Serial.println("LED ON – awake");

  analogReadResolution(12);

  // Wi‑Fi and ESP‑NOW initialisation
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP‑NOW init failed");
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

  // Print wake‑up reason
  esp_sleep_wakeup_cause_t wakeup = esp_sleep_get_wakeup_cause();
  if (wakeup == ESP_SLEEP_WAKEUP_TIMER) {
    Serial.println("Woken up by timer");
  } else {
    Serial.println("First boot or other wake‑up");
  }
}

void loop() {
  // Build and send data
  myData.sensor_id = SENSOR_ID;
  myData.raw_adc = analogRead(MOISTURE_PIN);
  myData.battery_mv = -1;
  myData.seq_num = sequence++;

  Serial.print("Sensor "); Serial.print(SENSOR_ID);
  Serial.print(" raw ADC: "); Serial.println(myData.raw_adc);

  // Send and wait for callback (max 500 ms)
  sendDone = false;
  sendSuccess = false;
  esp_err_t err = esp_now_send(receiverMac, (uint8_t*)&myData, sizeof(myData));
  if (err != ESP_OK) {
    Serial.println("esp_now_send failed");
  }

  unsigned long start = millis();
  while (!sendDone && (millis() - start) < 500) {
    delay(1);
  }

  if (sendSuccess) {
    Serial.println("Send success");
  } else {
    Serial.println("Send failed or timeout");
  }

  // *** TURN LED OFF – we are about to sleep ***
  digitalWrite(LED_PIN, LED_OFF);
  Serial.println("LED OFF – going to sleep");

  // Prepare deep sleep for 1 minute
  Serial.printf("Going to deep sleep for %d seconds\n", WAKEUP_INTERVAL);
  esp_sleep_enable_timer_wakeup(WAKEUP_INTERVAL * 1000000LL);  // microseconds
  esp_deep_sleep_start();
}