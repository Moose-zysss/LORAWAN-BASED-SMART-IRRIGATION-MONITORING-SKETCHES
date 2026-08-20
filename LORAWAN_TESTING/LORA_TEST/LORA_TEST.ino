// #include <WiFi.h>         // For Heltec LoRa32 (ESP32)
#include <ESP8266WiFi.h> // For ESP8266MOD
void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  Serial.print("MAC: ");
  Serial.println(WiFi.macAddress());
}
void loop() {
    Serial.print("MAC: ");
  Serial.println(WiFi.macAddress());
}