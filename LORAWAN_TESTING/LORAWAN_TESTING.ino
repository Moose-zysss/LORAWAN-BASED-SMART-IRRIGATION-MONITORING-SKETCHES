#include <ArduinoBLE.h>

// Pin Definitions
const int SENSOR_PIN = A0;
const int RELAY_PIN = 8;

// Calibration values (adjust to your sensor)
const int DRY_VALUE = 450;   // ADC when soil dry → 0% moisture
const int WET_VALUE = 300;   // ADC when soil wet → 100% moisture

// Automatic mode thresholds
const int THRESHOLD_DRY_PERCENT = 30;   // below 30% -> pump ON
const int THRESHOLD_WET_PERCENT = 50;   // above 50% -> pump OFF

// BLE Service and Characteristics
const char* serviceUuid = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
const char* moistureCharUuid = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
const char* pumpControlCharUuid = "beb5483e-36e1-4688-b7f5-ea07361b26a9";
const char* autoModeCharUuid = "beb5483e-36e1-4688-b7f5-ea07361b26aa";  // new characteristic

BLEService irrigationService(serviceUuid);
BLEUnsignedCharCharacteristic moistureCharacteristic(moistureCharUuid, BLERead | BLENotify);
BLEBooleanCharacteristic pumpControlCharacteristic(pumpControlCharUuid, BLERead | BLEWrite);
BLEBooleanCharacteristic autoModeCharacteristic(autoModeCharUuid, BLERead | BLEWrite);

bool pumpStatus = false;
bool isAutoMode = true;         // default auto mode ON

void setup() {
  Serial.begin(9600);
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, HIGH);

  if (!BLE.begin()) {
    Serial.println("Starting BLE failed!");
    while (1);
  }

  BLE.setLocalName("IrrigationController");
  BLE.setAdvertisedService(irrigationService);
  irrigationService.addCharacteristic(moistureCharacteristic);
  irrigationService.addCharacteristic(pumpControlCharacteristic);
  irrigationService.addCharacteristic(autoModeCharacteristic);
  BLE.addService(irrigationService);

  moistureCharacteristic.writeValue(0);
  pumpControlCharacteristic.writeValue(false);
  autoModeCharacteristic.writeValue(true);   // initial auto mode ON

  BLE.advertise();
  Serial.println("BLE Irrigation Controller ready. Waiting for connection...");
}

void loop() {
  BLEDevice central = BLE.central();
  if (central) {
    Serial.print("Connected to: ");
    Serial.println(central.address());
    Serial.println("Irrigation system active.");

    // Reset state for this connection
    isAutoMode = true;
    pumpStatus = false;
    digitalWrite(RELAY_PIN, LOW);
    pumpControlCharacteristic.writeValue(false);
    autoModeCharacteristic.writeValue(true);

    while (central.connected()) {
      // Read soil moisture
      int rawADC = analogRead(SENSOR_PIN);
      int moisturePercent = mapADCtoPercent(rawADC);
      moistureCharacteristic.writeValue(moisturePercent);

      // Handle auto mode change from app
      if (autoModeCharacteristic.written()) {
        isAutoMode = autoModeCharacteristic.value();
        Serial.print("Auto mode ");
        Serial.println(isAutoMode ? "ENABLED" : "DISABLED");
        // When auto mode is re-enabled, we must re-evaluate pump state
        if (isAutoMode) {
          // Force re-evaluation in the next loop iteration
          // No need to change pumpStatus here, the auto logic will handle it.
        }
      }

      // Handle manual pump command from app
      if (pumpControlCharacteristic.written()) {
        bool newPumpCmd = pumpControlCharacteristic.value();
        digitalWrite(RELAY_PIN, newPumpCmd ? HIGH : LOW);
        pumpStatus = newPumpCmd;
        // If manual command is received, we automatically DISABLE auto mode
        // (user wants manual control, so auto mode should be off)
        if (isAutoMode) {
          isAutoMode = false;
          autoModeCharacteristic.writeValue(false);
          Serial.println("Auto mode disabled due to manual command");
        }
        Serial.print("Manual command: Pump ");
        Serial.println(pumpStatus ? "ON" : "OFF");
      }

      // Automatic mode control
      if (isAutoMode) {
        if (!pumpStatus && moisturePercent <= THRESHOLD_DRY_PERCENT) {
          digitalWrite(RELAY_PIN, LOW);
          pumpStatus = true;
          pumpControlCharacteristic.writeValue(true);
          Serial.println("Auto mode: Pump ON (dry)");
        }
        else if (pumpStatus && moisturePercent >= THRESHOLD_WET_PERCENT) {
          digitalWrite(RELAY_PIN, HIGH);
          pumpStatus = false;
          pumpControlCharacteristic.writeValue(false);
          Serial.println("Auto mode: Pump OFF (wet)");
        }
      }

      delay(1000);
    }

    // Disconnected – turn pump off and reset
    digitalWrite(RELAY_PIN, LOW);
    pumpStatus = false;
    isAutoMode = true;
    pumpControlCharacteristic.writeValue(false);
    autoModeCharacteristic.writeValue(true);
    Serial.println("Disconnected. Waiting for new connection.");
  }

  delay(500);
}

int mapADCtoPercent(int adcValue) {
  if (adcValue >= DRY_VALUE) return 0;
  if (adcValue <= WET_VALUE) return 100;
  int percent = map(adcValue, DRY_VALUE, WET_VALUE, 0, 100);
  return constrain(percent, 0, 100);
}