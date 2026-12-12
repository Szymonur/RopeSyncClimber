#include "LoadCell.h"
#include "Config.h"
#include <limits.h>
bool LoadCell::begin() {
  hx_.begin(Config::HX_DOUT,Config::HX_SCK);
  initialized_=hx_.wait_ready_timeout(3000);
  return initialized_;
}
bool LoadCell::tare() {
  if (!initialized_ || !hx_.wait_ready_timeout(2000)) return false;
  hx_.tare(15);
  return true;
}
bool LoadCell::read(int32_t& rawDelta) {
  if (!initialized_ || !hx_.is_ready()) return false;
  long v=hx_.get_value(1);
  if (v<INT32_MIN || v>INT32_MAX) return false;
  rawDelta=static_cast<int32_t>(v);
  return true;
}
