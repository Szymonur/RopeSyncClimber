# RopeSync – firmware ESP32

Czujniki (HX711, BNO055, BMP280) → próbki 20 Hz → BLE → aplikacja RopeSync (ekran **Urządzenie**).

## Wgrywanie (PlatformIO w VS Code)

Dwa środowiska w `platformio.ini`:

| środowisko | co robi |
|---|---|
| `esp32dev-sim` | **symulacja czujników** – do testów na gołym ESP32 |
| `esp32dev` | prawdziwe czujniki |

Wybór: pasek stanu VS Code → `env:…`, albo `default_envs` w `platformio.ini`, albo
`pio run -e esp32dev -t upload`.

**Przed oddaniem urządzenia z czujnikami** ustaw `default_envs = esp32dev` i wgraj.
Symulator łatwo poznać: przedstawia się jako `sim-2.0.0`, LED1 (zasilanie) miga, w Serial Monitor
widać `TRYB SYMULACJI`, w każdej próbce ustawiony jest bit `SIMULATED`, a aplikacja zapisuje
sesję jako `synthetic`.

## Struktura

| plik | rola |
|---|---|
| `include/Protocol.h` | format ramek BLE v2 – **jedyne źródło prawdy**, musi zgadzać się z `lib/ble/protocol.ts` w aplikacji |
| `include/SampleAggregator.h` | składa próbkę 20 Hz z czujników o różnych częstotliwościach |
| `include/SensorSource.h` | wspólny interfejs źródła danych |
| `RealSensors`, `LoadCell`, `MotionSensor` | prawdziwe czujniki |
| `SimSensors` | symulator (scenariusz wspinaczki z wpinkami i odpadnięciem, 150 s) |
| `BleLink` | BLE: rozgłaszanie, komendy, powiadomienia |
| `main.cpp` | stan sesji, takt 20 Hz, komendy |
| `include/Config.h` | piny, częstotliwości, kalibracja tensometru |
| `test/host/` | test na komputerze (bez ESP32) |

## Jak powstaje próbka

Co 50 ms (20 Hz) agregator zamyka okno:

- **IMU** (odczyt co 10 ms) – przyspieszenie i prędkość kątowa uśrednione z okna, kwaternion ostatni,
- **BMP280** (ok. 26 Hz) – ciśnienie uśrednione,
- **HX711** – przy 10 SPS co druga próbka to powtórzenie poprzedniej wartości (`LOAD_FRESH = 0`),
  przy 80 SPS średnia z ok. 4 odczytów.

Czujnik bez nowego odczytu dłużej niż limit (HX 500 ms, IMU 200 ms, BARO 400 ms) dostaje `*_OK = 0`
i zerowe wartości.

Odniesienie (tara tensometru, ciśnienie p0, orientacja zerowa) wyznaczane jest przy **START** ze
średniej z ostatniej sekundy – urządzenie powinno wtedy wisieć bez obciążenia i nieruchomo.
**TARE** zeruje tylko wysokość. Odniesienie idzie do telefonu raz, w komunikacie `CAL`.

## Piny (include/Config.h)

| element | GPIO |
|---|---|
| HX711 SCK / DT | 32 / 33 |
| I2C SDA / SCL (BNO055 + BMP280) | 21 / 22 |
| BNO055 RST | 23 |
| LED1 zasilanie / LED2 nagrywanie / LED3 połączenie | 17 / 18 / 16 |
| przycisk (nieużywany – sesją steruje aplikacja) | 19 |

Po starcie Serial Monitor (115200) wypisuje adresy znalezione na I2C i stan każdego czujnika (`[CZUJNIKI] ... OK / BRAK`).

## Do ustalenia na urządzeniu z czujnikami

- `LOAD_COUNTS_PER_N` w `Config.h` – skala tensometru (0 = nieskalibrowany; aplikacja zapisze wtedy tylko `load_raw`),
- `HX_RATE_SPS` – jak podłączony jest pin RATE (10 czy 80 SPS); do odpadnięć lepsze 80,
- `BNO_USE_MAGNETOMETER` – domyślnie tryb IMU bez magnetometru (metalowy sprzęt go przekłamuje).

## Test na komputerze

```bash
g++ -std=c++17 -O2 -Iinclude test/host/test_pipeline.cpp src/SimSensors.cpp -o /tmp/rs_test && /tmp/rs_test
```

Stary kod ESP-NOW (nadajnik do drugiego ESP) jest w `_old_espnow/` i nie jest kompilowany.
