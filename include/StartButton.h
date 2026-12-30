#pragma once
#include <stdint.h>
// Przycisk między GPIO a GND, z odfiltrowaniem drgań styków.
class StartButton {
 public:
  void begin();
  void update(uint32_t nowMs);  // raz na obieg loop(), przed odczytami niżej
  bool pressed() const { return pressedNow_; }  // chwila wciśnięcia (jeden obieg)
  bool held() const { return heldNow_; }        // właśnie minął czas przytrzymania (raz na wciśnięcie)
  bool down() const { return down_; }
  bool counting() const { return down_ && !fired_; }  // trwa odliczanie przytrzymania
  // Wciśnięcie zużyte na coś innego – dalsze trzymanie już nic nie zrobi
  void consume() { fired_ = true; }

 private:
  bool down_ = false, lastRead_ = false, fired_ = false;
  bool pressedNow_ = false, heldNow_ = false;
  uint32_t changedMs_ = 0, downSinceMs_ = 0;
};
