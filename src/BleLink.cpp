#include "BleLink.h"
#include <esp_arduino_version.h>

// Arduino-ESP32 4.x ma nową bibliotekę BLE (<BLE.h>, obiekty-uchwyty, lambdy),
// 3.x i starsze – dawną (<BLEDevice.h>, wskaźniki, klasy callbacków). Obsługujemy obie.
#if ESP_ARDUINO_VERSION_MAJOR >= 4
#include <BLE.h>
#define ROPESYNC_BLE_V4 1
#else
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#define ROPESYNC_BLE_V4 0
#endif

// Te same UUID co w aplikacji (constants/bluetooth.ts)
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

namespace {
volatile bool isConnected = false;
bool wasConnected = false;

portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
BleCommands pending;
volatile bool stopDuringSync = false;

void handleConnect() {
  isConnected = true;
  Serial.println("[BLE] telefon połączony");
}

void handleDisconnect() {
  isConnected = false;
  stopDuringSync = true;
  Serial.println("[BLE] telefon rozłączony");
}

// Komenda tekstowa z telefonu (wątek BLE) – tylko zapamiętujemy, obsługa w loop()
void handleCommand(String value) {
  value.trim();
  if (value.length() == 0) return;
  Serial.print("[BLE] komenda: ");
  Serial.println(value);
  portENTER_CRITICAL(&cmdMux);
  if (value == "START") pending.start = true;
  else if (value == "STOP") { pending.stop = true; stopDuringSync = true; }
  else if (value == "TARE") pending.tare = true;
  else if (value == "SYNC") { pending.sync = true; stopDuringSync = false; }
  else if (value == "INFO") pending.info = true;
  else if (value.startsWith("RATE:")) pending.rateHz = value.substring(5).toInt();
  portEXIT_CRITICAL(&cmdMux);
}

#if ROPESYNC_BLE_V4
// ----------------------------- Arduino-ESP32 4.x -----------------------------
const BLEUUID SVC_UUID(SERVICE_UUID);
const BLEUUID CHR_UUID(CHARACTERISTIC_UUID);
BLEServer server;
BLECharacteristic characteristic;
#else
// ----------------------------- Arduino-ESP32 3.x -----------------------------
BLEServer* server = nullptr;
BLECharacteristic* characteristic = nullptr;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { handleConnect(); }
  void onDisconnect(BLEServer*) override { handleDisconnect(); }
};

class CharacteristicCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override { handleCommand(String(c->getValue().c_str())); }
};
#endif
}  // namespace

void BleLink::begin(const char* name) {
#if ROPESYNC_BLE_V4
  BTStatus status = BLE.begin(name);
  if (!status) Serial.printf("[BLE] błąd inicjalizacji: %s\n", status.toString());
  // Telefon negocjuje MTU; ESP musi pozwolić na ramki większe niż domyślne 20 B
  BLE.setMTU(517);

  server = BLE.createServer();
  server.onConnect([](BLEServer&, const BLEConnInfo&) { handleConnect(); });
  server.onDisconnect([](BLEServer&, const BLEConnInfo&, uint8_t) { handleDisconnect(); });
  server.advertiseOnDisconnect(true);

  BLEService service = server.createService(SVC_UUID);
  characteristic = service.createCharacteristic(
      CHR_UUID, BLEProperty::Read | BLEProperty::Write | BLEProperty::Notify, BLEPermission::ReadWriteOpen);
  characteristic.onWrite([](BLECharacteristic& c, const BLEConnInfo&) { handleCommand(c.getStringValue()); });
  server.start();  // wymagane w 4.x: zatwierdza bazę GATT

  BLEAdvertising advertising = BLE.getAdvertising();
  advertising.addServiceUUID(SVC_UUID);
  advertising.setScanResponse(true);
  BLE.startAdvertising();
#else
  BLEDevice::init(name);
  BLEDevice::setMTU(517);

  server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService* service = server->createService(SERVICE_UUID);
  characteristic = service->createCharacteristic(
      CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_WRITE);
  characteristic->setCallbacks(new CharacteristicCallbacks());
  service->start();

  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);
  BLEDevice::startAdvertising();
#endif
  Serial.printf("[BLE] rozgłaszam jako \"%s\"\n", name);
}

bool BleLink::connected() const { return isConnected; }

BleCommands BleLink::take() {
  portENTER_CRITICAL(&cmdMux);
  BleCommands out = pending;
  pending = BleCommands();
  portEXIT_CRITICAL(&cmdMux);
  return out;
}

bool BleLink::syncCancelled() const { return stopDuringSync || !isConnected; }

void BleLink::sendText(const String& text) {
  sendFrame(reinterpret_cast<const uint8_t*>(text.c_str()), text.length());
}

void BleLink::sendFrame(const uint8_t* data, size_t len) {
  if (!isConnected) return;
#if ROPESYNC_BLE_V4
  characteristic.notify(data, len);
#else
  characteristic->setValue(const_cast<uint8_t*>(data), len);
  characteristic->notify();
#endif
}

void BleLink::maintain() {
#if !ROPESYNC_BLE_V4
  // W 3.x rozgłaszanie po rozłączeniu trzeba wznowić ręcznie (4.x: advertiseOnDisconnect)
  if (!isConnected && wasConnected) {
    delay(300);  // stos BLE musi domknąć połączenie
    server->startAdvertising();
  }
#endif
  wasConnected = isConnected;
}
