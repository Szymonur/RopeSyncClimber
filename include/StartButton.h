#pragma once
#include <stdint.h>
class StartButton {
public:
  void begin();
  bool pressed(); // pojedyncze zdarzenie po debounce
private:
  bool stable_=true,lastRead_=true;
  uint32_t changedMs_=0;
};
