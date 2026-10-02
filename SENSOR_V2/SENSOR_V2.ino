/**
 * @file    SENSOR_NODE_2.ino
 * @brief   ESP32-C3 deep-sleep soil moisture sensor with ESP-NOW uplink
 * @version 1.1.0
 *
 * Sends a 16-byte SensorData packet to the Heltec V4 gateway every
 * WAKEUP_INTERVAL seconds via ESP-NOW, then returns to deep sleep.
 */

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <Adafruit_NeoPixel.h>

// ------------------- CONFIGURATION -------------------
#define MOISTURE_PIN       0
#define SENSOR_ID          1
#define WAKEUP_INTERVAL    15      // seconds

// Must match ESP_NOW_CHANNEL on the gateway
#define ESP_NOW_CHANNEL    1

// RGB LED (ESP32-C3 Super Mini built-in)
#define RGB_PIN            8
#define NUM_LEDS           1
#define LED_BRIGHTNESS     20

// ==== REPLACE WITH YOUR GATEWAY MAC (printed at boot) ====
uint8_t receiverMac[] = {0x10, 0xBD, 0xA3, 0x5B, 0x02, 0x30};
// =========================================================

// Wire format — MUST match the gateway byte-for-byte (16 bytes).
typedef struct {
    int          sensor_id;
    int          raw_adc;
    int          battery_mv;   // -1 = not measured
    unsigned int seq_num;
} SensorData;

static_assert(sizeof(SensorData) == 16, "Wire format must be 16 bytes");

SensorData myData;
RTC_DATA_ATTR unsigned int sequence = 0;

Adafruit_NeoPixel pixels(NUM_LEDS, RGB_PIN, NEO_GRB + NEO_KHZ800);

volatile bool sendDone    = false;
volatile bool sendSuccess = false;

void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
    sendDone    = true;
    sendSuccess = (status == ESP_NOW_SEND_SUCCESS);
}

void setRGB(uint8_t r, uint8_t g, uint8_t b) {
    pixels.setBrightness(LED_BRIGHTNESS);
    pixels.setPixelColor(0, pixels.Color(r, g, b));
    pixels.show();
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.printf("\n[BOOT] ESP32-C3 Sensor Node #%d\n", SENSOR_ID);

    // 1. RGB LED — blue = awake
    pixels.begin();
    setRGB(0, 0, 50);

    // 2. Read moisture sensor (12-bit ADC), average 8 samples
    analogReadResolution(12);
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) {
        sum += analogRead(MOISTURE_PIN);
        delay(2);
    }
    int raw = (int)(sum / 8);
    Serial.printf("Moisture ADC: %d (avg of 8)\n", raw);

    // 3. Build packet
    myData.sensor_id  = SENSOR_ID;
    myData.raw_adc    = raw;
    myData.battery_mv = -1;
    myData.seq_num    = sequence++;

    // 4. WiFi + ESP-NOW  — pin the channel explicitly
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(100);                                  // let the radio settle

    esp_err_t chErr = esp_wifi_set_channel(ESP_NOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (chErr != ESP_OK) {
        Serial.printf("Channel set failed: %d\n", chErr);
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW init failed");
        setRGB(50, 0, 0); delay(1000); ESP.restart();
    }
    esp_now_register_send_cb(onDataSent);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, receiverMac, 6);
    peerInfo.channel = ESP_NOW_CHANNEL;          // explicit, not 0
    peerInfo.encrypt = false;
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("Peer add failed");
        setRGB(50, 0, 0); delay(1000); ESP.restart();
    }

    // 5. Send
    sendDone    = false;
    sendSuccess = false;
    esp_err_t err = esp_now_send(receiverMac, (uint8_t*)&myData, sizeof(myData));
    if (err != ESP_OK) {
        Serial.printf("esp_now_send failed: %d\n", err);
        setRGB(50, 0, 0);
    }

    // 6. Wait for TX callback (max 500 ms)
    unsigned long start = millis();
    while (!sendDone && (millis() - start) < 500) delay(1);

    // 7. Result indicator
    if (sendSuccess) {
        Serial.println("Send success");
        setRGB(0, 50, 0); delay(200);
    } else {
        Serial.println("Send failed or timeout");
        setRGB(50, 0, 0); delay(200);
    }

    // 8. Sleep
    setRGB(0, 0, 0);
    Serial.printf("Deep sleep for %d s (next seq=%u)\n",
                  WAKEUP_INTERVAL, sequence);
    esp_sleep_enable_timer_wakeup((uint64_t)WAKEUP_INTERVAL * 1000000ULL);
    esp_deep_sleep_start();
}

void loop() {}