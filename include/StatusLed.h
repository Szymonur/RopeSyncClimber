#pragma once
class StatusLed {
public:
  void begin();
  void setSensorsHealthy(bool value);
  void setConnected(bool value);
};
