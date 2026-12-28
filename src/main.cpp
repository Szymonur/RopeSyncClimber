// RopeSync – firmware ESP32: czujniki -> próbki 20 Hz -> BLE -> aplikacja.
// Format danych: include/Protocol.h. Źródło odczytów: prawdziwe czujniki albo symulator
// (ROPESYNC_SIMULATE_SENSORS, ustawiane środowiskiem w platformio.ini).
#include <Arduino.h>
#include <string.h>
#include "Config.h"
#include "Protocol.h"
#include "SampleAggregator.h"
#include "SensorSource.h"
#include "BleLink.h"
#include "StatusLed.h"

#if ROPESYNC_SIMULATE_SENSORS
#include "SimSensors.h"
static SimSensors sensors;
#else
#include "RealSensors.h"
static RealSensors sensors;
#endif

static SampleAggregator aggregator(ROPESYNC_SIMULATE_SENSORS != 0);
static BleLink ble;
static StatusLed leds;
static String firmwareVersion;

// --- Stan strumienia ---
static uint8_t sessionTag = 0;
static bool sessionActive = false;  // od START do STOP
static bool linkUp = false;
static uint32_t rateHz = Config::DEFAULT_RATE_HZ;
static uint32_t periodMs = 1000 / Config::DEFAULT_RATE_HZ;
static uint32_t sessionStartMs = 0, nextTickMs = 0, seq = 0, overruns = 0;
static uint8_t frame[Proto::frameSize(Proto::MAX_SAMPLES_PER_FRAME)];
static uint8_t buffered = 0;
static uint8_t lastStatus = 0;
static uint32_t nextDebugMs = 0;

static_assert(Config::SAMPLES_PER_FRAME >= 1 && Config::SAMPLES_PER_FRAME <= Proto::MAX_SAMPLES_PER_FRAME, "SAMPLES_PER_FRAME");
static_assert(Config::SYNC_SAMPLES_PER_FRAME >= 1 && Config::SYNC_SAMPLES_PER_FRAME <= Proto::MAX_SAMPLES_PER_FRAME, "SYNC_SAMPLES_PER_FRAME");

// ---------------------------------------------------------------------------

static void putSample(uint8_t index, const Proto::WireSample& s) {
  memcpy(frame + Proto::HEADER_SIZE + index * Proto::SAMPLE_SIZE, &s, Proto::SAMPLE_SIZE);
}

static void sendFrame(uint8_t type, uint8_t count) {
  if (count == 0) return;
  Proto::FrameHeader h = {type, Proto::VERSION, count, sessionTag};
  memcpy(frame, &h, sizeof(h));
  ble.sendFrame(frame, Proto::frameSize(count));
}

static String optInt(bool valid, long value) { return valid ? String(value) : String(); }
static String optFloat(bool valid, float value, int digits) { return valid ? String(value, digits) : String(); }

// CAL:<znacznik>:<t_ms>:<load_tare_raw>:<load_counts_per_n>:<p0_pa>:<ref_qw>:<ref_qx>:<ref_qy>:<ref_qz>:<temp_c>
static void sendCal(const Reference& r, uint8_t tag, uint32_t tMs, float countsPerN) {
  String s = "CAL:" + String(tag) + ":" + String(tMs) + ":" + optInt(r.loadValid, r.loadTareRaw) + ":" +
             optFloat(countsPerN > 0, countsPerN, 4) + ":" + optFloat(r.pressureValid, r.p0Pa, 2) + ":" +
             optFloat(r.quatValid, r.qw, 6) + ":" + optFloat(r.quatValid, r.qx, 6) + ":" +
             optFloat(r.quatValid, r.qy, 6) + ":" + optFloat(r.quatValid, r.qz, 6) + ":" +
             optFloat(r.tempValid, r.tempC, 2);
  ble.sendText(s);
}

static void sendCurrentCal() {
  const Reference& r = aggregator.reference();
  int32_t t = static_cast<int32_t>(r.atMs - sessionStartMs);
  sendCal(r, sessionTag, t > 0 ? static_cast<uint32_t>(t) : 0, sensors.loadCountsPerN());
}

// Nowa numeracja próbek; znacznik sesji odróżnia ramki starej i nowej numeracji
static void resetStream(uint32_t now) {
  sessionTag++;
  seq = 0;
  overruns = 0;
  buffered = 0;
  sessionStartMs = now;
  nextTickMs = now + periodMs;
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
}

// Strumień na żywo ze stałym taktem (bez dryfu jak przy delay())
static void tick(uint32_t now) {
  if (static_cast<int32_t>(now - nextTickMs) < 0) return;
  // Za duże opóźnienie (np. blokada BLE) – nie nadrabiamy serią, tylko liczymy przepełnienie
  if (static_cast<int32_t>(now - nextTickMs) > static_cast<int32_t>(periodMs * 5)) {
    overruns++;
    nextTickMs = now;
  }
  nextTickMs += periodMs;

  Proto::WireSample s;
  aggregator.emit(now, s);
  lastStatus = s.status;
  if (!linkUp) return;  // bez telefonu tylko domykamy okno (diody dalej pokazują stan czujników)

  s.seq = seq++;
  s.t_ms = now - sessionStartMs;
  putSample(buffered++, s);
  if (buffered >= Config::SAMPLES_PER_FRAME) {
    sendFrame(Proto::FRAME_LIVE, buffered);
    buffered = 0;
  }
}

// Tryb SYNC: wysyła rekordy "z pamięci" najszybciej, jak pozwala BLE.
// Pamięci na prawdziwe dane jeszcze nie ma – w symulacji generujemy 5 min nagrania.
static void runSync() {
  buffered = 0;
#if ROPESYNC_SIMULATE_SENSORS
  Serial.println("[SYNC] start");
  SimSensors memory;
  SampleAggregator memAgg(true);
  memory.restartScenario(0, 1000);
  for (uint32_t t = 0u - 1000u; t != 0; t += 5) pollSensors(memory, memAgg, t);
  memAgg.resetWindow();
  memAgg.captureReference(0, true, true, true);

  ble.sendText("META:" + String(Config::SYNC_RECORDS));
  delay(30);
  sendCal(memAgg.reference(), sessionTag, 0, memory.loadCountsPerN());
  delay(30);

  uint32_t virtualMs = 0, sent = 0;
  while (sent < Config::SYNC_RECORDS && !ble.syncCancelled()) {
    uint8_t count = 0;
    while (count < Config::SYNC_SAMPLES_PER_FRAME && sent < Config::SYNC_RECORDS) {
      uint32_t windowEnd = virtualMs + periodMs;
      for (uint32_t t = virtualMs + 5; static_cast<int32_t>(windowEnd - t) >= 0; t += 5) pollSensors(memory, memAgg, t);
      virtualMs = windowEnd;
      Proto::WireSample s;
      memAgg.emit(virtualMs, s);
      s.seq = sent++;
      s.t_ms = virtualMs;
      putSample(count++, s);
    }
    sendFrame(Proto::FRAME_SYNC, count);
    delay(Config::SYNC_FRAME_DELAY_MS);
  }
  Serial.printf("[SYNC] wysłano %lu rekordów\n", static_cast<unsigned long>(sent));
#else
  ble.sendText("META:0");
  delay(30);
#endif
  if (ble.connected()) ble.sendText("END");
  resetStream(millis());
}

static void handleCommands(const BleCommands& c, uint32_t now) {
  if (c.rateHz > 0) {
    uint32_t hz = static_cast<uint32_t>(c.rateHz);
    if (hz < Config::MIN_RATE_HZ) hz = Config::MIN_RATE_HZ;
    if (hz > Config::MAX_RATE_HZ) hz = Config::MAX_RATE_HZ;
    rateHz = hz;
    periodMs = 1000 / rateHz;
    nextTickMs = now + periodMs;
    ble.sendText("ACK:RATE:" + String(rateHz));
  }

  if (c.stop) {
    // Najpierw resztka bufora, potem ACK z licznikiem – telefon wylicza z niego zgubione próbki
    sendFrame(Proto::FRAME_LIVE, buffered);
    buffered = 0;
    ble.sendText("ACK:STOP:" + String(sessionTag) + ":" + String(seq) + ":" + String(overruns));
    sessionActive = false;
    resetStream(now);
  }

  if (c.start) {
    resetStream(now);
    captureFullReference(now);
    sessionActive = true;
    // ACK wychodzi PRZED pierwszą ramką nowej sesji (powiadomienia jednej charakterystyki są uporządkowane)
    ble.sendText("ACK:START:" + String(sessionTag) + ":" + String(rateHz) + ":" + firmwareVersion);
    sendCurrentCal();
  }

  if (c.tare) {
    // TARA = zero wysokości (nowe p0). Tensometr i orientację zeruje tylko START.
    aggregator.captureReference(now, false, true, false);
    ble.sendText("ACK:TARE");
    sendCurrentCal();
  }

  if (c.info) {
    ble.sendText("INFO:" + String(Proto::VERSION) + ":" + String(rateHz) + ":" + firmwareVersion);
    sendCurrentCal();
  }

  if (c.sync && !sessionActive) runSync();
}

static void debugPrint(uint32_t now) {
  if (static_cast<int32_t>(now - nextDebugMs) < 0) return;
  nextDebugMs = now + 2000;
  using namespace Proto::StatusBits;
  Serial.printf("[%s] tel:%s sesja:%s znacznik:%u seq:%lu status:0x%02X (HX:%c IMU:%c BARO:%c)\n",
                ROPESYNC_SIMULATE_SENSORS ? "SYM" : "CZUJ", linkUp ? "tak" : "nie", sessionActive ? "tak" : "nie",
                sessionTag, static_cast<unsigned long>(seq), lastStatus, (lastStatus & LOAD_OK) ? '+' : '-',
                (lastStatus & IMU_OK) ? '+' : '-', (lastStatus & BARO_OK) ? '+' : '-');
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  firmwareVersion = String(ROPESYNC_SIMULATE_SENSORS ? "sim-" : "") + Config::FIRMWARE_VERSION;
  Serial.println();
  Serial.println("RopeSync firmware " + firmwareVersion + ", protokół v" + String(Proto::VERSION));
#if ROPESYNC_SIMULATE_SENSORS
  Serial.println("!!! TRYB SYMULACJI – dane są generowane, czujniki nie są odczytywane !!!");
#endif

  leds.begin();
  sensors.begin();
  ble.begin(Config::BLE_NAME);

  uint32_t now = millis();
  resetStream(now);
  captureFullReference(now);
  Serial.println("Gotowe, czekam na połączenie BLE...");
}

void loop() {
  uint32_t now = millis();
  pollSensors(sensors, aggregator, now);

  bool connected = ble.connected();
  if (connected && !linkUp) {
    // Nowe połączenie = nowa numeracja strumienia i świeże odniesienie dla podglądu
    resetStream(now);
    captureFullReference(now);
  }
  if (!connected && linkUp) sessionActive = false;  // aplikacja zamknie sesję jako przerwaną
  linkUp = connected;

  BleCommands commands = ble.take();
  if (connected) handleCommands(commands, now);

  tick(millis());
  ble.maintain();

  leds.update(ROPESYNC_SIMULATE_SENSORS != 0, connected, sessionActive);
  debugPrint(now);
  delay(1);
}
