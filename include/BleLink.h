#pragma once
// Łącze BLE z aplikacją: jedna charakterystyka (NOTIFY do telefonu, WRITE z telefonu).
// Komendy przychodzą w wątku BLE – tu są tylko zapamiętywane, a obsługuje je loop().
#include <Arduino.h>

struct BleCommands {
  bool start = false, stop = false, tare = false, sync = false, info = false;
  int rateHz = 0;
};

class BleLink {
 public:
  void begin(const char* name);
  bool connected() const;
  // Pobiera i czyści komendy odebrane od ostatniego wywołania
  BleCommands take();
  // Przerwanie trwającej synchronizacji (STOP albo rozłączenie)
  bool syncCancelled() const;
  void sendText(const String& text);
  void sendFrame(const uint8_t* data, size_t len);
  // Wznawia rozgłaszanie po rozłączeniu – wywoływać w loop()
  void maintain();
};
