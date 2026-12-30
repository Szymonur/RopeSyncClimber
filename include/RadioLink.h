#pragma once
// Łącze ESP-NOW z urządzeniem asekurującego: nadaje i zapomina (opis: LinkPacket.h).
#include <Arduino.h>
#include "LinkPacket.h"
#include "Protocol.h"

struct RadioCommands {
  bool start = false, stop = false, tare = false;
};

// Diagnostyka od poprzedniego odczytu
struct RadioStats {
  uint16_t sent = 0;
  uint16_t skipped = 0;  // radio było jeszcze zajęte poprzednim pakietem – próbka poleci jako kopia
  uint16_t errors = 0;
};

class RadioLink {
 public:
  bool begin();
  bool ready() const { return ready_; }
  bool connected() const;  // asekurujący nadaje sygnał obecności
  RadioCommands take();    // komendy odebrane od ostatniego wywołania
  uint8_t lastCommandId() const;
  int signalDbm() const;            // jak asekurujący słyszy wspinacza
  uint8_t receivedPercent() const;  // ile pakietów do niego dochodzi

  // Dokłada próbkę i od razu wysyła pakiet. Nigdy nie czeka.
  void send(uint8_t session, const Proto::WireSample& sample, const Link::StatusPayload& status, uint32_t calTms,
            const Link::CalPayload& cal);
  RadioStats takeStats();

 private:
  bool ready_ = false;
  uint16_t packet_ = 0;
  Proto::WireSample history_[Link::MAX_SAMPLES];
  uint8_t historyCount_ = 0, historySession_ = 0;
  RadioStats stats_;
};
