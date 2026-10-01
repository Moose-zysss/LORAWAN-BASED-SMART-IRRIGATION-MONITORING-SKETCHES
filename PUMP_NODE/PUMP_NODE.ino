/**
 * @file    Heltec_V4_Gateway.ino
 * @brief   ESP-NOW -> LoRa Gateway for Heltec WiFi LoRa 32 V4
 * @version 2.3.0
 *
 * Receives SensorData packets over ESP-NOW from ESP32-C3 sensor nodes,
 * aggregates the latest moisture readings, and forwards them over LoRa.
 *
 * FQBN:   Heltec-esp32:esp32:heltec_wifi_lora_32_V4
 * Libs:   RadioLib 7.x, U8g2
 *
 * At boot the gateway prints its own MAC. Paste that MAC into the
 * sensor node's receiverMac[] array.
 */

#include <Arduino.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// =========================================================================
//  CONFIGURATION
// =========================================================================
#define FW_VERSION          "2.3.0"
#define SERIAL_BAUD         115200

// ESP-NOW channel (must match sensor node)
#define ESP_NOW_CHANNEL     1

// LoRa parameters (must match receiver node)
#define LORA_FREQ_MHZ       868.0
#define LORA_BW_KHZ         125.0
#define LORA_SF             12
#define LORA_CR             8
#define LORA_SYNC_WORD      0x12
#define LORA_TX_POWER_DBM   22
#define LORA_PREAMBLE_LEN   8
#define LORA_TCXO_VOLTAGE   3.3

// Heltec WiFi LoRa 32 V4 pinout
#define LORA_NSS            8
#define LORA_SCK            9
#define LORA_MOSI           10
#define LORA_MISO           11
#define LORA_RST            12
#define LORA_BUSY           13
#define LORA_DIO1           14
#define FEM_EN              2
#define FEM_PA              46

#define OLED_SDA            17
#define OLED_SCL            18
#define OLED_RST            21
#define VEXT_PIN            36

// Application
#define SENSOR_COUNT        3
#define DRY_VALUE           2600
#define WET_VALUE           1800
#define INVALID_MOISTURE    0xFF
#define INVALID_BATTERY     (-1)

#define LORA_SEND_INTERVAL  5000UL
#define SENSOR_TIMEOUT_MS   30000UL
#define DISPLAY_UPDATE_MS   1000UL

// =========================================================================
//  DATA STRUCTURES
// =========================================================================
// Wire format — MUST match the sensor node (ESP32-C3).
// Both are 32-bit targets, no packing -> 16 bytes.
typedef struct {
    int          sensor_id;
    int          raw_adc;
    int          battery_mv;    // -1 = not measured
    unsigned int seq_num;
} SensorData;

static_assert(sizeof(SensorData) == 16,
              "SensorData must be 16 bytes; check sensor sketch.");

// LoRa payload — MUST match receiver node. Packed = 9 bytes.
typedef struct __attribute__((packed)) {
    uint8_t  sensor1_moisture;
    uint8_t  sensor2_moisture;
    uint8_t  sensor3_moisture;
    uint16_t sensor1_seq;
    uint16_t sensor2_seq;
    uint16_t sensor3_seq;
} LoRaPayload;

static_assert(sizeof(LoRaPayload) == 9,
              "LoRaPayload must be 9 bytes; check receiver sketch.");

// =========================================================================
//  GLOBALS
// =========================================================================
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, OLED_RST, OLED_SCL, OLED_SDA);

struct SensorInfo {
    uint8_t  moisture;
    int16_t  battery_mv;
    uint16_t seq_num;
    uint32_t last_seen;
    bool     received;
};
SensorInfo sensors[SENSOR_COUNT + 1];

unsigned long lastLoRaSend      = 0;
unsigned long lastDisplayUpdate = 0;
bool          loraSendPending   = false;
uint32_t      espNowRxCount     = 0;
uint32_t      espNowRxDropped   = 0;

// =========================================================================
//  PROTOTYPES
// =========================================================================
void setupPins();
void setupDisplay();
void setupLoRa();
void setupESPNow();
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len);
void updateSensorData(const SensorData *data);
void updateDisplay();
void sendLoRaPacket();
uint8_t rawToMoisturePercent(uint16_t raw);
void handleError(const char *msg);

// =========================================================================
//  SETUP
// =========================================================================
void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(1000);
    Serial.printf("\n[BOOT] Heltec V4 Gateway v%s\n", FW_VERSION);

    setupPins();
    setupDisplay();
    setupLoRa();
    setupESPNow();

    for (int i = 1; i <= SENSOR_COUNT; i++) {
        sensors[i].received   = false;
        sensors[i].moisture   = INVALID_MOISTURE;
        sensors[i].battery_mv = INVALID_BATTERY;
        sensors[i].seq_num    = 0;
        sensors[i].last_seen  = 0;
    }

    updateDisplay();
    Serial.println("[READY] Gateway initialized.");
    Serial.printf("[INFO] Paste this MAC into sensor receiverMac[]: %s\n",
                  WiFi.macAddress().c_str());
}

// =========================================================================
//  LOOP
// =========================================================================
void loop() {
    unsigned long now = millis();

    // Sensor timeout
    for (int i = 1; i <= SENSOR_COUNT; i++) {
        if (sensors[i].received && (now - sensors[i].last_seen > SENSOR_TIMEOUT_MS)) {
            sensors[i].received = false;
            Serial.printf("[TIMEOUT] Sensor %d lost\n", i);
        }
    }

    // LoRa TX throttle
    if (loraSendPending && (now - lastLoRaSend >= LORA_SEND_INTERVAL)) {
        sendLoRaPacket();
        lastLoRaSend    = now;
        loraSendPending = false;
    }

    // OLED refresh
    if (now - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
        updateDisplay();
        lastDisplayUpdate = now;
    }

    delay(10);
}

// =========================================================================
//  HARDWARE SETUP
// =========================================================================
void setupPins() {
    pinMode(VEXT_PIN, OUTPUT);
    digitalWrite(VEXT_PIN, LOW);   // enable OLED + antenna power
    delay(10);

    pinMode(FEM_EN, OUTPUT);
    digitalWrite(FEM_EN, HIGH);
    pinMode(FEM_PA, OUTPUT);
    digitalWrite(FEM_PA, HIGH);
}

void setupDisplay() {
    Wire.begin(OLED_SDA, OLED_SCL);
    display.begin();
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 10, "Gateway Init...");
    display.sendBuffer();
    Serial.println("[OLED] Initialized");
}

void setupLoRa() {
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

    Serial.print("[LoRa] Init SX1262... ");
    int state = radio.begin(
        LORA_FREQ_MHZ,
        LORA_BW_KHZ,
        LORA_SF,
        LORA_CR,
        LORA_SYNC_WORD,
        LORA_TX_POWER_DBM,
        LORA_PREAMBLE_LEN,
        LORA_TCXO_VOLTAGE
    );

    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("FAILED (%d)\n", state);
        handleError("LoRa Init Failed");
        while (1) delay(1000);
    }

    radio.setDio2AsRfSwitch(true);
    radio.setCurrentLimit(140);
    radio.setCRC(true);

    Serial.println("OK");
    Serial.printf("[LoRa] %.1f MHz SF%d BW%.0f kHz TX %d dBm\n",
                  LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, LORA_TX_POWER_DBM);
}

void setupESPNow() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(200);                       // let the radio settle

    esp_wifi_set_ps(WIFI_PS_NONE);    // critical: disable power save

    // Pin channel before init...
    esp_wifi_set_channel(ESP_NOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    Serial.printf("[WiFi] MAC: %s\n", WiFi.macAddress().c_str());
    Serial.printf("[WiFi] Channel: %d\n", ESP_NOW_CHANNEL);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESP-NOW] init failed");
        handleError("ESP-NOW Init Failed");
        while (1) delay(1000);
    }

    // ...and again after init, because esp_now_init() can reset it.
    esp_wifi_set_channel(ESP_NOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    esp_now_register_recv_cb(onDataRecv);
    Serial.println("[ESP-NOW] Ready");
}

// =========================================================================
//  ESP-NOW RX
// =========================================================================
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    espNowRxCount++;

    if (len != (int)sizeof(SensorData)) {
        espNowRxDropped++;
        Serial.printf("[ESP-NOW] Size mismatch: got %d, expected %d\n",
                      len, (int)sizeof(SensorData));
        return;
    }

    SensorData received;
    memcpy(&received, data, sizeof(received));

    if (received.sensor_id < 1 || received.sensor_id > SENSOR_COUNT) {
        espNowRxDropped++;
        Serial.printf("[ESP-NOW] Bad sensor_id %d\n", received.sensor_id);
        return;
    }

    if (info && info->src_addr) {
        Serial.printf("[ESP-NOW] RX from %02X:%02X:%02X:%02X:%02X:%02X\n",
                      info->src_addr[0], info->src_addr[1], info->src_addr[2],
                      info->src_addr[3], info->src_addr[4], info->src_addr[5]);
    }

    updateSensorData(&received);
    loraSendPending = true;
}

void updateSensorData(const SensorData *data) {
    uint8_t id = (uint8_t)data->sensor_id;

    sensors[id].moisture   = rawToMoisturePercent((uint16_t)data->raw_adc);
    sensors[id].battery_mv = (int16_t)data->battery_mv;
    sensors[id].seq_num    = (uint16_t)data->seq_num;
    sensors[id].last_seen  = millis();
    sensors[id].received   = true;

    if (data->battery_mv < 0) {
        Serial.printf("[DATA] S%d Raw=%4d Moisture=%3d%% Batt=-- Seq=%lu\n",
                      id, data->raw_adc, sensors[id].moisture,
                      (unsigned long)data->seq_num);
    } else {
        Serial.printf("[DATA] S%d Raw=%4d Moisture=%3d%% Batt=%4dmV Seq=%lu\n",
                      id, data->raw_adc, sensors[id].moisture,
                      data->battery_mv, (unsigned long)data->seq_num);
    }
}

// =========================================================================
//  LoRa TX
// =========================================================================
void sendLoRaPacket() {
    LoRaPayload payload;

    payload.sensor1_moisture = sensors[1].received ? sensors[1].moisture : INVALID_MOISTURE;
    payload.sensor2_moisture = sensors[2].received ? sensors[2].moisture : INVALID_MOISTURE;
    payload.sensor3_moisture = sensors[3].received ? sensors[3].moisture : INVALID_MOISTURE;
    payload.sensor1_seq      = sensors[1].received ? sensors[1].seq_num  : 0;
    payload.sensor2_seq      = sensors[2].received ? sensors[2].seq_num  : 0;
    payload.sensor3_seq      = sensors[3].received ? sensors[3].seq_num  : 0;

    int state = radio.transmit((uint8_t *)&payload, sizeof(payload));

    if (state == RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] TX OK | S1:%3d%% S2:%3d%% S3:%3d%% | RX=%lu drop=%lu\n",
                      payload.sensor1_moisture,
                      payload.sensor2_moisture,
                      payload.sensor3_moisture,
                      (unsigned long)espNowRxCount,
                      (unsigned long)espNowRxDropped);
    } else {
        Serial.printf("[LoRa] TX FAILED (%d)\n", state);
    }
}

// =========================================================================
//  OLED
// =========================================================================
void updateDisplay() {
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    display.drawStr(0, 10, "Gateway v" FW_VERSION);
    display.drawHLine(0, 12, 128);

    int y = 24;
    for (int id = 1; id <= SENSOR_COUNT; id++) {
        char buf[32];

        snprintf(buf, sizeof(buf), "S%d:", id);
        display.drawStr(0, y, buf);

        if (sensors[id].received) {
            snprintf(buf, sizeof(buf), "%3d%%", sensors[id].moisture);
            display.drawStr(24, y, buf);

            if (sensors[id].battery_mv >= 0) {
                snprintf(buf, sizeof(buf), "%4dmV", sensors[id].battery_mv);
            } else {
                snprintf(buf, sizeof(buf), "Seq:%u", sensors[id].seq_num);
            }
            display.drawStr(64, y, buf);
        } else {
            display.drawStr(24, y, "--%");
            display.drawStr(64, y, "Seq:--");
        }
        y += 12;
    }
    display.sendBuffer();
}

// =========================================================================
//  UTILITIES
// =========================================================================
uint8_t rawToMoisturePercent(uint16_t raw) {
    int percent = map(raw, DRY_VALUE, WET_VALUE, 0, 100);
    return (uint8_t)constrain(percent, 0, 100);
}

void handleError(const char *msg) {
    Serial.printf("[ERROR] %s\n", msg);
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 20, "ERROR");
    display.drawStr(0, 34, msg);
    display.sendBuffer();
}