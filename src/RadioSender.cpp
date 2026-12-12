#include "RadioSender.h"
#include "Config.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Arduino.h>
#include <string.h>
static const uint8_t BROADCAST_MAC[6]={0xff,0xff,0xff,0xff,0xff,0xff};
static portMUX_TYPE ackMux=portMUX_INITIALIZER_UNLOCKED;
static uint32_t ackTime=0, ackSession=0;
static bool hasAck=false;
static void onReceive(const esp_now_recv_info_t *info,const uint8_t *data,int len){
  if(len!=(int)sizeof(AckPacket)) return;
  AckPacket ack; memcpy(&ack,data,sizeof(ack));
  if(ack.magic!=ACK_MAGIC) return;
  portENTER_CRITICAL(&ackMux);
  ackSession=ack.session;ackTime=millis();hasAck=true;
  portEXIT_CRITICAL(&ackMux);
}
bool RadioSender::begin(){
  WiFi.mode(WIFI_STA);WiFi.disconnect();WiFi.setChannel(Config::WIFI_CHANNEL);
  if(esp_now_init()!=ESP_OK) return false;
  esp_now_register_recv_cb(onReceive);
  esp_now_peer_info_t peer={};
  memcpy(peer.peer_addr,BROADCAST_MAC,6);
  peer.channel=Config::WIFI_CHANNEL;peer.ifidx=WIFI_IF_STA;peer.encrypt=false;
  ready_=esp_now_add_peer(&peer)==ESP_OK;
  return ready_;
}
bool RadioSender::send(const SensorPacket& p){
  return ready_ && esp_now_send(BROADCAST_MAC,reinterpret_cast<const uint8_t*>(&p),sizeof(p))==ESP_OK;
}
bool RadioSender::connected(uint32_t session)const{
  uint32_t t,s;bool known;
  portENTER_CRITICAL(&ackMux);
  t=ackTime;s=ackSession;known=hasAck;
  portEXIT_CRITICAL(&ackMux);
  return known && s==session && (uint32_t)(millis()-t)<Config::ACK_TIMEOUT_MS;
}
