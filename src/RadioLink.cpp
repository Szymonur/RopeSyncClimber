#include "RadioLink.h"
#include "Config.h"
#include "EspNowRadio.h"

static_assert(Config::SAMPLE_COPIES + 1 <= Link::MAX_SAMPLES, "SAMPLE_COPIES: najwyzej 4");

namespace {
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
RadioCommands pending;
volatile bool everHeard = false;
volatile uint32_t lastBeaconMs = 0;
volatile uint8_t lastCmdId = 0, percent = 0;
volatile int rssi = 0;
// Pakiet przekazany do radia, jeszcze nienadany. Nie dokładamy kolejnych, więc wewnętrzna
// kolejka ESP-NOW też nie może urosnąć.
volatile bool inAir = false;
volatile uint32_t inAirSinceMs = 0;
constexpr uint32_t IN_AIR_LIMIT_MS = 200;  // zabezpieczenie, gdyby radio nie zgłosiło końca

// Wątek Wi-Fi: tylko zapamiętujemy, obsługa w loop()
void onReceive(const esp_now_recv_info_t*, const uint8_t* data, int len) {
  Link::Beacon b;
  if (len != static_cast<int>(sizeof(b))) return;
  memcpy(&b, data, sizeof(b));
  if (b.magic != Link::BEACON_MAGIC || b.version != Link::VERSION || b.network != Link::NETWORK) return;
  lastBeaconMs = millis();
  everHeard = true;
  rssi = b.rssi;
  percent = b.receivedPercent;
  if (b.cmdId == 0 || b.cmdId == lastCmdId) return;
  lastCmdId = b.cmdId;
  portENTER_CRITICAL(&mux);
  if (b.command == Link::Command::START) { pending.start = true; pending.stop = false; }
  else if (b.command == Link::Command::STOP) { pending.stop = true; pending.start = false; }
  else if (b.command == Link::Command::TARE) pending.tare = true;
  portEXIT_CRITICAL(&mux);
}

void onSent(const esp_now_send_info_t*, esp_now_send_status_t) { inAir = false; }
}  // namespace

bool RadioLink::begin() {
  // Moduł nRF24, jeśli jest jeszcze na płytce, ma milczeć
  if (Config::NRF_CE >= 0) { pinMode(Config::NRF_CE, OUTPUT); digitalWrite(Config::NRF_CE, LOW); }
  if (Config::NRF_CSN >= 0) { pinMode(Config::NRF_CSN, OUTPUT); digitalWrite(Config::NRF_CSN, HIGH); }
  ready_ = EspNowRadio::begin(onReceive) && esp_now_register_send_cb(onSent) == ESP_OK;
  if (ready_) WiFi.setSleep(false);  // wspinacz nie używa Bluetooth, więc radio może słuchać bez przerw
  Serial.printf("[RADIO] ESP-NOW: %s\n", ready_ ? "OK" : "BLAD");
  return ready_;
}

bool RadioLink::connected() const {
  const uint32_t last = lastBeaconMs;
  return everHeard && millis() - last < Config::LINK_TIMEOUT_MS;
}
uint8_t RadioLink::lastCommandId() const { return lastCmdId; }
int RadioLink::signalDbm() const { return rssi; }
uint8_t RadioLink::receivedPercent() const { return percent; }

RadioCommands RadioLink::take() {
  portENTER_CRITICAL(&mux);
  RadioCommands out = pending;
  pending = RadioCommands();
  portEXIT_CRITICAL(&mux);
  return out;
}

RadioStats RadioLink::takeStats() {
  RadioStats out = stats_;
  stats_ = RadioStats();
  return out;
}

void RadioLink::send(uint8_t session, const Proto::WireSample& sample, const Link::StatusPayload& status,
                     uint32_t calTms, const Link::CalPayload& cal) {
  constexpr uint8_t KEEP = Config::SAMPLE_COPIES + 1;
  if (session != historySession_) historyCount_ = 0;  // kopie tylko z tej samej numeracji
  historySession_ = session;
  if (historyCount_ == KEEP) memmove(history_, history_ + 1, (KEEP - 1) * sizeof(history_[0]));
  else historyCount_++;
  history_[historyCount_ - 1] = sample;

  if (!ready_) return;
  const uint32_t now = millis();
  if (inAir && now - inAirSinceMs < IN_AIR_LIMIT_MS) {
    stats_.skipped++;
    return;
  }
  uint8_t data[Link::MAX_PACKET];
  Link::PacketHeader h{};
  h.magic = Link::DATA_MAGIC;
  h.version = Link::VERSION;
  h.network = Link::NETWORK;
  h.packet = packet_++;
  h.session = session;
  h.sampleCount = historyCount_;
  h.calTms = calTms;
  h.status = status;
  h.cal = cal;
  memcpy(data, &h, sizeof(h));
  memcpy(data + sizeof(h), history_, historyCount_ * sizeof(history_[0]));
  inAirSinceMs = now;
  inAir = true;
  if (esp_now_send(EspNowRadio::broadcastAddress(), data, sizeof(h) + historyCount_ * sizeof(history_[0])) == ESP_OK) {
    stats_.sent++;
  } else {
    inAir = false;
    stats_.errors++;
  }
}
