#include "StartButton.h"
#include "Config.h"
#include <Arduino.h>
void StartButton::begin(){if(Config::START_BUTTON_PIN>=0) pinMode(Config::START_BUTTON_PIN,INPUT_PULLUP);}
bool StartButton::pressed(){
  if(Config::START_BUTTON_PIN<0) return false;
  bool current=digitalRead(Config::START_BUTTON_PIN)==HIGH;
  if(current!=lastRead_) changedMs_=millis();
  lastRead_=current;
  if(current!=stable_ && millis()-changedMs_>=Config::BUTTON_DEBOUNCE_MS){
    stable_=current;
    return !stable_;
  }
  return false;
}
