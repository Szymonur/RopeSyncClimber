# RopeSync – firmware wspinacza

Czujniki (HX711, BNO055, BMP280) → próbki 20 Hz → ESP-NOW (radio wbudowane w ESP32) → urządzenie asekurującego (`belayer_platformio`) → BLE → aplikacja RopeSync.

Sesję zaczyna i kończy **przycisk** albo aplikacja. Przycisk trzeba przytrzymać **5 s** (`BUTTON_HOLD_MS`), LED2 miga wtedy wolno. Przy starcie LED2 zaczyna potem migać szybko: puść przycisk, a po 3 s (`BUTTON_TARE_DELAY_MS`) liczona jest tara – urządzenie musi wisieć nieruchomo, bez obciążenia liny. Wciśnięcie w tym czasie anuluje start.

## Wgrywanie (PlatformIO w VS Code)

Dwa środowiska w `platformio.ini`:

| środowisko | co robi |
|---|---|
| `esp32dev-sim` | **symulacja czujników** – do testów na gołym ESP32 |
| `esp32dev` | prawdziwe czujniki |

Wybór: pasek stanu VS Code → `env:…`, albo `default_envs` w `platformio.ini`, albo
`pio run -e esp32dev -t upload`.

**Przed oddaniem urządzenia z czujnikami** ustaw `default_envs = esp32dev` i wgraj.
Symulator łatwo poznać: przedstawia się jako `sim-4.0.0`, LED1 (zasilanie) miga, w Serial Monitor
widać `TRYB SYMULACJI`, w każdej próbce ustawiony jest bit `SIMULATED`, a aplikacja zapisuje
sesję jako `synthetic`.

## Struktura

| plik | rola |
|---|---|
| `include/Protocol.h` | format próbki i protokół BLE – **identyczny** w `belayer_platformio`, zgodny z `lib/ble/protocol.ts` w aplikacji |
| `include/LinkPacket.h`, `include/EspNowRadio.h` | pakiet radiowy i ustawienia radia – **identyczny** w `belayer_platformio` |
| `include/SampleAggregator.h` | składa próbkę 20 Hz z czujników o różnych częstotliwościach |
| `include/SensorSource.h` | wspólny interfejs źródła danych |
| `RealSensors`, `LoadCell`, `MotionSensor` | prawdziwe czujniki |
| `SimSensors` | symulator (scenariusz wspinaczki z wpinkami i odpadnięciem, 150 s) |
| `RadioLink` | wysyłanie bez kolejki i potwierdzeń, komendy, wykrywanie łączności |
| `StartButton` | przycisk start/stop |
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

Odniesienie (tara tensometru, ciśnienie p0, orientacja zerowa) wyznaczane jest przy starcie sesji ze
średniej z ostatniej sekundy – urządzenie powinno wtedy wisieć bez obciążenia i nieruchomo.
**TARE** zeruje tylko wysokość. Odniesienie (`CAL`) jest w każdym pakiecie.

## Piny (include/Config.h)

| element | GPIO |
|---|---|
| HX711 SCK / DT | 33 / 34 |
| I2C SDA / SCL (BNO055 + BMP280) | 22 / 23 |
| BNO055 RST | 25 |
| LED1 zasilanie / LED2 sesja / LED3 łączność z asekurującym | 18 / 17 / 16 |
| przycisk start/stop (do GND) | 21 |
| nieużywany moduł nRF24: CSN / CE (trzymany w uśpieniu) | 15 / 5 |

## Łączność (ESP-NOW)

Liczą się bieżące dane, nie komplet:

- co 50 ms leci jeden pakiet, wysłany raz: bieżąca próbka, **kopie 2 poprzednich** (`SAMPLE_COPIES` w `Config.h`), stan sesji i odniesienie,
- nie ma kolejki, potwierdzeń ani ponawiania; co nie doszło podczas przerwy, przepada, a po powrocie zasięgu dane są od razu bieżące,
- asekurujący niezależnie nadaje ok. 4 razy/s sygnał obecności: po nim świeci LED3 i w nim idą komendy z aplikacji.

Obie strony muszą mieć tę samą wersję `LinkPacket.h`, więc po jej zmianie wgraj **oba** urządzenia.

W Serial Monitorze: `dochodzi` to procent pakietów odebranych przez asekurującego, `sygnal` to siła sygnału (im bliżej zera, tym lepiej), `pominiete` to pakiety niewysłane, bo radio było jeszcze zajęte.

Po starcie Serial Monitor (115200) wypisuje adresy znalezione na I2C stan każdego czujnika (`[CZUJNIKI] ... OK / BRAK`) i radia (`[RADIO]`).

## Do ustalenia na urządzeniu z czujnikami

- `LOAD_COUNTS_PER_N` w `Config.h` – skala tensometru, teraz 445,16. Dane treningowe modelu powstały przy 500; różnicę wyrównuje `MODEL_FORCE_FACTOR` w `belayer_platformio`. Przy 0 model nie działa,
- `HX_RATE_SPS` – jak podłączony jest pin RATE (10 czy 80 SPS); do odpadnięć lepsze 80,
- `BNO_USE_MAGNETOMETER` – domyślnie tryb IMU bez magnetometru (metalowy sprzęt go przekłamuje).

## Test na komputerze

```bash
g++ -std=c++17 -O2 -Iinclude test/host/test_pipeline.cpp src/SimSensors.cpp -o /tmp/rs_test && /tmp/rs_test
```

Stary kod ESP-NOW (nadajnik do drugiego ESP) jest w `_old_espnow/` i nie jest kompilowany.
