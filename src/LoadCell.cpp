#include "LoadCell.h"
#include "Config.h"

bool LoadCell::begin() {
  hx_.begin(Config::HX_DOUT, Config::HX_SCK);
  initialized_ = hx_.wait_ready_timeout(1000);
  return initialized_;
}

bool LoadCell::read(int32_t& raw) {
  // Ponowna próba, gdy HX711 nie odpowiedział przy starcie (np. podłączony później)
  if (!hx_.is_ready()) return false;
  initialized_ = true;
  raw = static_cast<int32_t>(hx_.read());  // 24 bity ze znakiem, mieści się w int32
  return true;
}
