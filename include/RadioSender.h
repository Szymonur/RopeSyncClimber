#pragma once
#include <stdint.h>
#include "SensorPacket.h"
class RadioSender {
public:
  bool begin();
  bool send(const SensorPacket& packet);
  bool connected(uint32_t currentSession) const;
private:
  bool ready_=false;
};
