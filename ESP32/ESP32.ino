#include <WiFi.h>
#include <esp_now.h>
#include <U8g2lib.h>
#include <Wire.h>

// OLED: SDA=4, SCL=15 (Heltec V2)
U8G2_SSD1306_128X64_NONAME_F_SW_I2C u8g2(U8G2_R0, /*clock=*/15, /*data=*/4, /*reset=*/U8X8_PIN_NONE);

// Replace with your ESP8266MOD's MAC address (e.g., 40:F5:20:3F:6F:4C)
uint8_t receiverMac[] = {0x40, 0xF5, 0x20, 0x3F, 0x6F, 0x4C};

typedef struct {
  int value;
  char message[32];
} DataPacket;

DataPacket myData;
esp_now_peer_info_t peerInfo;

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Send status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "OK" : "FAIL");
  
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.setCursor(0, 50);
  if (status == ESP_NOW_SEND_SUCCESS)
    u8g2.drawStr(0, 50, "Last: OK   ");
  else
    u8g2.drawStr(0, 50, "Last: FAIL ");
  u8g2.sendBuffer();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Starting Heltec ESP-NOW Transmitter");

  // Initialize OLED
  Wire.begin(4, 15);
  u8g2.begin();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB08_tr);
  u8g2.drawStr(0, 10, "ESP-NOW TX");
  u8g2.sendBuffer();

  // Wi-Fi in station mode
  WiFi.mode(WIFI_STA);
  Serial.print("My MAC: ");
  Serial.println(WiFi.macAddress());
  u8g2.drawStr(0, 25, WiFi.macAddress().c_str());
  u8g2.sendBuffer();
  delay(1500);

  // ESP-NOW init
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    u8g2.drawStr(0, 40, "ESP-NOW Error");
    u8g2.sendBuffer();
    return;
  }

  esp_now_register_send_cb(OnDataSent);

  // Add peer (ESP8266)
  memcpy(peerInfo.peer_addr, receiverMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  // ifidx not set – defaults to 0 (STA interface)

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Peer add failed");
    u8g2.drawStr(0, 40, "Peer Error");
    u8g2.sendBuffer();
    return;
  }

  u8g2.drawStr(0, 40, "Ready");
  u8g2.sendBuffer();
  Serial.println("Ready to send");
}

void loop() {
  myData.value = random(0, 100);
  strcpy(myData.message, "Hello ESP8266!");
  
  esp_err_t result = esp_now_send(receiverMac, (uint8_t *)&myData, sizeof(myData));
  if (result == ESP_OK) {
    Serial.println("Sending packet...");
  } else {
    Serial.println("Send error");
  }
  delay(3000);
}