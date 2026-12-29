// Hexapod v2. ESP32 DOIT DevKit V1, UART2 to Servo2040 at 115200.
#include "protocol.h"
#include <atomic>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ---- Nordic UART Service UUIDs (must match the joystick web app) ----
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_RX_UUID "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // phone -> ESP32 (write)
#define CHAR_TX_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // ESP32 -> phone (notify)

// ---- UART to Servo2040 ----
#define LINK     Serial2
#define UART_RX  16
#define UART_TX  17

BLECharacteristic *txChar = nullptr;
std::atomic<bool> deviceConnected{false};

String uartBuf = "";   // assembles incoming UART lines from the Servo2040

// Send a line up to the phone as a BLE notification (if connected).
void notifyPhone(const String &line) {
  if (!deviceConnected || txChar == nullptr) return;
  txChar->setValue((uint8_t *)line.c_str(), line.length());
  txChar->notify();
}

// ---- BLE connection state ----
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    deviceConnected = true;
    Serial.println("[BLE] Phone connected");
  }
  void onDisconnect(BLEServer *s) override {
    deviceConnected = false;
    LINK.print("X\n"); // invalidate motion immediately, even if the browser vanished
    Serial.println("[BLE] Phone disconnected; advertising again");
    s->getAdvertising()->start();
  }
};

// ---- A command arrived from the phone -> forward to Servo2040 ----
class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String cmd = c->getValue();
    Packet checked;
    if (!deviceConnected || !decodePacket(cmd.c_str(),cmd.length(),checked)) {
      LINK.print("X\n");
      return;
    }
    cmd += '\n';
    LINK.print(cmd);
  }
};

void setup() {
  Serial.begin(115200);
  LINK.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  LINK.print("X\n");
  delay(300);

  BLEDevice::init("Hexapod-ESP32");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService *service = server->createService(SERVICE_UUID);

  // TX: ESP32 -> phone, notify
  txChar = service->createCharacteristic(
      CHAR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());

  // RX: phone -> ESP32, write
  BLECharacteristic *rxChar = service->createCharacteristic(
      CHAR_RX_UUID, BLECharacteristic::PROPERTY_WRITE);
  rxChar->setCallbacks(new RxCallbacks());

  service->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("[BLE] Advertising as 'Hexapod-ESP32'. Bridge ready.");
}

void loop() {
  // Forward everything the Servo2040 sends back, line by line, to the phone.
  while (LINK.available()) {
    char c = LINK.read();
    if (c == '\n') {
      uartBuf.trim();
      if (uartBuf.length() > 0) {
        Serial.print("[UART->BLE] ");
        Serial.println(uartBuf);
        notifyPhone(uartBuf);        // state or power -> phone
      }
      uartBuf = "";
    } else if (c != '\r') {
      uartBuf += c;
      // safety: don't let a missing newline grow the buffer forever
      if (uartBuf.length() > 120) uartBuf = "";
    }
  }
}
