#pragma once
class StatusLed {
 public:
  void begin();
  // Wywoływać w każdym obiegu loop()
  void update(bool simulated, bool connected, bool recording, bool taring, bool holding);
};
