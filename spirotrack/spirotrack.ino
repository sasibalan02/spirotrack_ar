#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// BLE Service and Characteristic UUIDs
#define SERVICE_UUID        "12345678-1234-5678-1234-56789abcdef0"
#define CHARACTERISTIC_UUID "abcdef12-3456-7890-abcd-ef1234567890"

// Flow sensor setup
static const int flowPin = 4;  // YFS201 signal connected to GPIO4
static const float K = 0.15f;

static volatile unsigned long lastPulseTime = 0;
static int frequency = 0;
static bool interrupted = 0;
static volatile unsigned long totalMicroTime = 0;

uint16_t volume;
uint16_t FEV1 = 0;
uint16_t FVC = 0;
uint8_t PEF = 0;
float ratio = 0;

uint8_t previousflow = 0;
bool blowingStarted = false;
unsigned long lastFlowMicroTime = 0;
const unsigned long FLOW_TIMEOUT = 2000000; // 2 seconds

// BLE Characteristic pointer
BLECharacteristic *pCharacteristic;
BLEServer *pServer;

// ISR for flow sensor pulse
void IRAM_ATTR pulseISR() {
  unsigned long now = micros();
  if (lastPulseTime > 0) {
    unsigned long pulseInterval = now - lastPulseTime;
    if (pulseInterval > 0 && pulseInterval < 2000000) {
      frequency = 1000000.0 / pulseInterval;
      totalMicroTime += pulseInterval;
    }
  }
  interrupted = 1;
  lastPulseTime = now;
}

void setup() {
  Serial.begin(115200);
  Serial.println("Starting BLE Flow Sensor Service...");

  // BLE initialization
  BLEDevice::init("ESP32_Flow_Monitor");
  pServer = BLEDevice::createServer();
  BLEService *pService = pServer->createService(SERVICE_UUID);

  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ   |
    BLECharacteristic::PROPERTY_NOTIFY
  );

  pCharacteristic->addDescriptor(new BLE2902());

  pService->start();
  BLEAdvertising *pAdvertising = pServer->getAdvertising();
  pAdvertising->start();

  Serial.println("BLE Service started and advertising!");

  // Flow sensor pin setup
  pinMode(flowPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(flowPin), pulseISR, FALLING);
}

void loop() {
  uint8_t flow_rate = K * frequency;
  float delta_Time;
  float totalTime;

  if (frequency) {
    delta_Time = 1000.0f / frequency;
  }

  if (interrupted) {
    if (!blowingStarted && flow_rate > 0) {
      blowingStarted = true;
      volume = 0;
      FEV1 = 0;
      FVC = 0;
      PEF = 0;
      totalMicroTime = 0;
      Serial.println("Blowing started...");
    }

    if (blowingStarted) {
      if (flow_rate > 0) {
        volume += flow_rate * 0.0167f * delta_Time;
      }

      totalTime = totalMicroTime / 1e6;

      if (PEF < flow_rate) {
        PEF = flow_rate;
      }

      if (totalTime <= 1.0) {
        FEV1 = volume;
      }

      if (FVC > 0) {
        ratio = (float)FEV1 / FVC;
      }

      FVC = volume;
      lastFlowMicroTime = micros();
    }

    interrupted = 0;
    previousflow = flow_rate;
  }

  // When blowing stops
  if (blowingStarted && (micros() - lastFlowMicroTime > FLOW_TIMEOUT)) {
    blowingStarted = false;
    frequency = 0;
    flow_rate = 0;

    // Prepare data string to send once
    char bleData[80];
    snprintf(bleData, sizeof(bleData),
             "FEV1: %u mL, FVC: %u mL, PEF: %u L/min, Ratio: %.2f%%",
             FEV1, FVC, PEF, ratio * 100);

    Serial.println(bleData);

    // Send only once after blowing ends
    if (pServer->getConnectedCount() > 0) {
      pCharacteristic->setValue(bleData);
      pCharacteristic->notify();
      Serial.println("BLE data notified once!");
    } else {
      Serial.println("No BLE client connected. Data not sent.");
    }

    // Reset values for next test
    FEV1 = 0;
    FVC = 0;
    PEF = 0;
    ratio = 0;
    totalMicroTime = 0;
  }

  delay(10);
}
