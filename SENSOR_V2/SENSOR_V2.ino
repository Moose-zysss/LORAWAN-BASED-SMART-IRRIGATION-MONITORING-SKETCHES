#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <Adafruit_NeoPixel.h>   // For RGB LED – install via Library Manager

// ------------------- CONFIGURATION -------------------
#define MOISTURE_PIN     0          // ADC pin for moisture sensor
#define SENSOR_ID        1          // unique ID for this sensor node
#define WAKEUP_INTERVAL  10         // seconds between readings

// RGB LED configuration (WS2812)
#define RGB_PIN          8          // GPIO8 (built‑in RGB on ESP32-C3 Super Mini)
#define NUM_LEDS         1          // one LED
#define LED_BRIGHTNESS   20         // 0–255, keep low to save power

// Receiver MAC address (your Heltec LoRa32 gateway)
uint8_t receiverMac[] = {0x88, 0x13, 0xBF, 0xFD, 0x44, 0x98};   // CHANGE THIS!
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

// NeoPixel object
Adafruit_NeoPixel pixels(NUM_LEDS, RGB_PIN, NEO_GRB + NEO_KHZ800);

// Flags for send status
volatile bool sendDone = false;
volatile bool sendSuccess = false;

// ESP‑NOW send callback
void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  sendDone = true;
  sendSuccess = (status == ESP_NOW_SEND_SUCCESS);
}

// ===== HELPER FUNCTION: Set RGB colour =====
void setRGB(uint8_t r, uint8_t g, uint8_t b) {
  pixels.setBrightness(LED_BRIGHTNESS);
  pixels.setPixelColor(0, pixels.Color(r, g, b));
  pixels.show();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] ESP32-C3 Sensor Node (RGB)");

  // 1. Initialise RGB LED – turn it blue to indicate awake
  pixels.begin();
  setRGB(0, 0, 50);       // dim blue = awake
  Serial.println("RGB LED: BLUE – awake");

  // 2. Read moisture sensor (12‑bit ADC)
  analogReadResolution(12);
  int raw = analogRead(MOISTURE_PIN);
  Serial.print("Moisture ADC: "); Serial.println(raw);

  // 3. Prepare data packet
  myData.sensor_id = SENSOR_ID;
  myData.raw_adc = raw;
  myData.battery_mv = -1;   // battery not measured
  myData.seq_num = sequence++;

  // 4. Wi‑Fi and ESP‑NOW initialisation
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP‑NOW init failed");
    setRGB(50, 0, 0);        // red = error
    delay(1000);
    ESP.restart();
  }
  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Peer add failed");
    setRGB(50, 0, 0);        // red = error
    delay(1000);
    ESP.restart();
  }

  // 5. Send data
  sendDone = false;
  sendSuccess = false;
  esp_err_t err = esp_now_send(receiverMac, (uint8_t*)&myData, sizeof(myData));
  if (err != ESP_OK) {
    Serial.println("esp_now_send failed");
    setRGB(50, 0, 0);        // red = send error
  }

  // 6. Wait for callback (max 500 ms)
  unsigned long start = millis();
  while (!sendDone && (millis() - start) < 500) {
    delay(1);
  }

  // 7. Indicate result with RGB
  if (sendSuccess) {
    Serial.println("Send success");
    setRGB(0, 50, 0);        // green = success
    delay(200);
  } else {
    Serial.println("Send failed or timeout");
    setRGB(50, 0, 0);        // red = failure
    delay(200);
  }

  // 8. Turn off RGB and go to deep sleep
  setRGB(0, 0, 0);           // off
  Serial.println("RGB OFF – sleeping");
  Serial.printf("Going to deep sleep for %d seconds\n", WAKEUP_INTERVAL);
  esp_sleep_enable_timer_wakeup(WAKEUP_INTERVAL * 1000000LL);
  esp_deep_sleep_start();
}

void loop() {
  // Not used – everything runs once per wake‑up
}