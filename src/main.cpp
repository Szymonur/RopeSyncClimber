#include <Arduino.h>
#include "Config.h"
#include "SensorPacket.h"
#include "LoadCell.h"
#include "MotionSensor.h"
#include "RadioSender.h"
#include "StatusLed.h"
#include "StartButton.h"

LoadCell loadCell;
MotionSensor motion;
RadioSender radio;
StatusLed leds;
StartButton startButton;

enum class State { IDLE, CLIMBING };
State state=State::IDLE;
bool loadReady=false,radioReady=false;
uint32_t session=0,sequence=0,nextSampleMs=0;

void startClimbing(){
  // Koniecznie uruchomic bez obciazenia liny i z nieruchomym IMU.
  leds.setSensorsHealthy(false);
  bool tareOK=loadCell.tare();
  bool orientationOK=motion.zeroOrientation();
  if(!tareOK || !orientationOK) {
    state=State::IDLE;
    return;
  }
  session++;
  sequence=0;
  nextSampleMs=millis();
  state=State::CLIMBING;
}

void setup(){
  Serial.begin(115200); // opcjonalne debugowanie
  leds.begin();startButton.begin();
  loadReady=loadCell.begin(); // bez automatycznego tarowania
  motion.begin();
  radioReady=radio.begin();
  // Czerwona dioda zasilania jest sprzętowa.
}

void loop(){
  if(startButton.pressed()) {
    if(state==State::IDLE) startClimbing();
    else { state=State::IDLE; leds.setSensorsHealthy(false); }
  }
  leds.setConnected(radioReady && radio.connected(session));
  if(state!=State::CLIMBING) return;
  uint32_t now=millis();
  if((int32_t)(now-nextSampleMs)<0) return;
  nextSampleMs=now+Config::SAMPLE_INTERVAL_MS;
  SensorPacket p={};
  p.magic=DATA_MAGIC;
  p.session=session;
  p.timestampMs=now;
  p.sequence=sequence++;
  if(loadReady && loadCell.read(p.loadRawDelta)) p.flags|=PacketFlags::HX_OK;
  motion.read(p);
  constexpr uint8_t all=PacketFlags::HX_OK|PacketFlags::IMU_OK|PacketFlags::BARO_OK;
  bool healthy=(p.flags&all)==all;
  leds.setSensorsHealthy(healthy);
  if(radioReady) radio.send(p); // wysylamy rowniez flagi bledu, do diagnostyki
}
