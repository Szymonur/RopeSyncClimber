#include "StatusLed.h"
#include "Config.h"
#include <Arduino.h>
static void setLed(int pin,bool activeHigh,bool on) {
  if(pin<0) return;
  digitalWrite(pin,(on==activeHigh)?HIGH:LOW);
}
void StatusLed::begin() {
  if(Config::GREEN_LED_PIN>=0) pinMode(Config::GREEN_LED_PIN,OUTPUT);
  if(Config::BLUE_LED_PIN>=0) pinMode(Config::BLUE_LED_PIN,OUTPUT);
  setSensorsHealthy(false);setConnected(false);
}
void StatusLed::setSensorsHealthy(bool v){setLed(Config::GREEN_LED_PIN,Config::GREEN_LED_ACTIVE_HIGH,v);}
void StatusLed::setConnected(bool v){setLed(Config::BLUE_LED_PIN,Config::BLUE_LED_ACTIVE_HIGH,v);}
