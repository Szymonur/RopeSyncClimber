// RopeSync – firmware wspinacza: czujniki -> próbki 20 Hz -> ESP-NOW -> urządzenie asekurującego.
// Format próbki: include/Protocol.h, pakiet radiowy: include/LinkPacket.h.
// Sesję zaczyna i kończy przycisk albo komenda z aplikacji (telefon -> BLE -> asekurujący -> ESP-NOW).
#include <Arduino.h>
#include <string.h>
#include "Config.h"
#include "LinkPacket.h"
#include "Protocol.h"
#include "RadioLink.h"
#include "SampleAggregator.h"
#include "SensorSource.h"
#include "StartButton.h"
#include "StatusLed.h"

#if ROPESYNC_SIMULATE_SENSORS
#include "SimSensors.h"
static SimSensors sensors;
#else
#include "RealSensors.h"
static RealSensors sensors;
#endif

static SampleAggregator aggregator(ROPESYNC_SIMULATE_SENSORS != 0);
static RadioLink radio;
static StartButton button;
static StatusLed leds;
static String firmwareVersion;

// IDLE -> (przycisk 5 s) TARING -> SESSION -> IDLE; komenda START z aplikacji pomija TARING
enum class State : uint8_t { Idle, Taring, Session };
static State state = State::Idle;
static uint32_t tareAtMs = 0;

static constexpr uint32_t PERIOD_MS = 1000 / Config::SAMPLE_RATE_HZ;
static uint8_t sessionTag = 0;
static uint8_t calId = 0;
static bool linkUp = false;
static uint32_t streamStartMs = 0, nextTickMs = 0, seq = 0;
static uint16_t overruns = 0;
static uint8_t lastStatus = 0;
static uint32_t nextDebugMs = 0;
// Ostatnio zakończona sesja – powtarzana w każdym pakiecie
static bool hasEnded = false;
static uint8_t endedSession = 0;
static uint32_t endedSamples = 0;

static bool due(uint32_t now, uint32_t at) { return static_cast<int32_t>(now - at) >= 0; }

// ---------------------------------------------------------------------------

static Link::CalPayload makeCal() {
  using namespace Link;
  const Reference& r = aggregator.reference();
  const float scale = sensors.loadCountsPerN();
  CalPayload c{};
  c.calId = calId;
  if (r.loadValid) { c.flags |= CalFlags::LOAD; c.loadTareRaw = r.loadTareRaw; }
  if (scale > 0) { c.flags |= CalFlags::SCALE; c.loadCountsPerN = scale; }
  if (r.pressureValid) { c.flags |= CalFlags::PRESSURE; c.p0Pa = r.p0Pa; }
  if (r.quatValid) {
    c.flags |= CalFlags::QUAT;
    c.qw = Proto::toI16(r.qw, Proto::QUAT_LSB);
    c.qx = Proto::toI16(r.qx, Proto::QUAT_LSB);
    c.qy = Proto::toI16(r.qy, Proto::QUAT_LSB);
    c.qz = Proto::toI16(r.qz, Proto::QUAT_LSB);
  }
  if (r.tempValid) { c.flags |= CalFlags::TEMP; c.tempCentiC = Proto::toI16(r.tempC, 100.0f); }
  return c;
}

static Link::StatusPayload makeStatus() {
  using namespace Link;
  StatusPayload s{};
  if (state == State::Session) s.flags |= StatusFlags::SESSION;
  if (state == State::Taring) s.flags |= StatusFlags::TARING;
  if (ROPESYNC_SIMULATE_SENSORS) s.flags |= StatusFlags::SIMULATED;
  if (hasEnded) s.flags |= StatusFlags::ENDED;
  s.lastCmdId = radio.lastCommandId();
  s.rateHz = Config::SAMPLE_RATE_HZ;
  s.sensors = lastStatus;
  s.overruns = overruns;
  s.endedSession = endedSession;
  s.endedSamples = endedSamples;
  memcpy(s.firmware, firmwareVersion.c_str(), std::min(sizeof(s.firmware), static_cast<size_t>(firmwareVersion.length())));
  return s;
}

// Nowa numeracja próbek; znacznik odróżnia ramki starej i nowej numeracji
static void resetStream(uint32_t now) {
  sessionTag++;
  seq = 0;
  overruns = 0;
  streamStartMs = now;
  nextTickMs = now + PERIOD_MS;
  aggregator.resetWindow();
}

// Pełne odniesienie: tara tensometru, p0 barometru, orientacja zerowa.
// Urządzenie powinno wtedy wisieć bez obciążenia liny i nieruchomo.
static void captureFullReference(uint32_t now) {
#if ROPESYNC_SIMULATE_SENSORS
  // Symulator: scenariusz zaczyna się od nowa, a historia z ostatniej sekundy to "stanie pod ścianą"
  sensors.restartScenario(now, 1000);
  aggregator.clearHistory();
  for (uint32_t t = now - 1000; static_cast<int32_t>(now - t) >= 0; t += 5) pollSensors(sensors, aggregator, t);
#endif
  aggregator.resetWindow();
  aggregator.captureReference(now, true, true, true);
  calId++;
}

static void startSession(uint32_t now) {
  resetStream(now);
  captureFullReference(now);
  state = State::Session;
  Serial.printf("[SESJA] start, znacznik %u\n", sessionTag);
}

static void stopSession(uint32_t now) {
  state = State::Idle;
  hasEnded = true;
  endedSession = sessionTag;
  endedSamples = seq;
  Serial.printf("[SESJA] koniec, próbki: %lu\n", static_cast<unsigned long>(seq));
  resetStream(now);
}

static void handleButton(uint32_t now) {
  button.update(now);
  switch (state) {
    case State::Idle:
      if (!button.held()) break;
      state = State::Taring;
      tareAtMs = now + Config::BUTTON_TARE_DELAY_MS;
      Serial.println("[SESJA] pusc przycisk i nie ruszaj - zaraz tara");
      break;
    case State::Taring:
      if (button.pressed()) {  // ponowne wciśnięcie przed startem = rezygnacja
        button.consume();
        state = State::Idle;
        Serial.println("[SESJA] start anulowany");
      } else if (button.down()) {
        tareAtMs = now + Config::BUTTON_TARE_DELAY_MS;  // czekamy na puszczenie przycisku
      }
      break;
    case State::Session:
      if (button.held()) stopSession(now);
      break;
  }
}

static void handleCommands(uint32_t now) {
  RadioCommands c = radio.take();
  if (c.stop) {
    if (state == State::Session) stopSession(now);
    else state = State::Idle;
  }
  if (c.start) {
    if (state != State::Session) startSession(now);  // inaczej sesja już trwa, np. z przycisku
  }
  if (c.tare) {
    // TARA = zero wysokości (nowe p0). Tensometr i orientację zeruje tylko START.
    aggregator.captureReference(now, false, true, false);
    calId++;
  }
}

// Strumień ze stałym taktem (bez dryfu jak przy delay())
static void tick(uint32_t now) {
  if (!due(now, nextTickMs)) return;
  // Za duże opóźnienie – nie nadrabiamy serią, tylko liczymy przepełnienie
  if (static_cast<int32_t>(now - nextTickMs) > static_cast<int32_t>(PERIOD_MS * 5)) {
    if (overruns < UINT16_MAX) overruns++;
    nextTickMs = now;
  }
  nextTickMs += PERIOD_MS;

  Proto::WireSample s;
  aggregator.emit(now, s);
  lastStatus = s.status;
  s.seq = seq++;
  s.t_ms = now - streamStartMs;
  // Od razu w eter, w sesji i poza nią (podgląd). Co nie dojdzie, przepada.
  const int32_t calAge = static_cast<int32_t>(aggregator.reference().atMs - streamStartMs);
  radio.send(sessionTag, s, makeStatus(), calAge > 0 ? static_cast<uint32_t>(calAge) : 0, makeCal());
}

static void debugPrint(uint32_t now) {
  if (!due(now, nextDebugMs)) return;
  nextDebugMs = now + 2000;
  using namespace Proto::StatusBits;
  Serial.printf("[%s] lacznosc:%s sesja:%s znacznik:%u seq:%lu status:0x%02X (HX:%c IMU:%c BARO:%c)\n",
                ROPESYNC_SIMULATE_SENSORS ? "SYM" : "CZUJ", linkUp ? "tak" : "nie",
                state == State::Session ? "tak" : "nie", sessionTag, static_cast<unsigned long>(seq), lastStatus,
                (lastStatus & LOAD_OK) ? '+' : '-', (lastStatus & IMU_OK) ? '+' : '-', (lastStatus & BARO_OK) ? '+' : '-');
  const RadioStats r = radio.takeStats();
  Serial.printf("[RADIO] wyslane:%u pominiete:%u bledy:%u", r.sent, r.skipped, r.errors);
  if (linkUp) Serial.printf(" | u asekurujacego: dochodzi %u%%, sygnal %d dBm", radio.receivedPercent(), radio.signalDbm());
  Serial.println();
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  firmwareVersion = String(ROPESYNC_SIMULATE_SENSORS ? "sim-" : "") + Config::FIRMWARE_VERSION;
  Serial.println();
  Serial.println("RopeSync wspinacz, firmware " + firmwareVersion);
#if ROPESYNC_SIMULATE_SENSORS
  Serial.println("!!! TRYB SYMULACJI – dane są generowane, czujniki nie są odczytywane !!!");
#endif

  leds.begin();
  button.begin();
  sensors.begin();
  // Losowy początek: po restarcie wspinacza asekurujący nie pomyli nowego strumienia ze starym
  sessionTag = static_cast<uint8_t>(esp_random());
  radio.begin();

  uint32_t now = millis();
  resetStream(now);
  captureFullReference(now);
  Serial.println("Gotowe: start przyciskiem albo z aplikacji.");
}

void loop() {
  uint32_t now = millis();
  pollSensors(sensors, aggregator, now);

  bool connected = radio.connected();
  if (connected && !linkUp && state == State::Idle) {
    // Świeże odniesienie dla podglądu na żywo. W trakcie sesji łączność niczego nie zeruje.
    resetStream(now);
    captureFullReference(now);
  }
  linkUp = connected;

  handleButton(now);
  handleCommands(now);
  if (state == State::Taring && due(now, tareAtMs)) startSession(now);

  tick(millis());

  leds.update(ROPESYNC_SIMULATE_SENSORS != 0, connected, state == State::Session, state == State::Taring,
              button.counting());
  debugPrint(now);
  delay(1);
}
