# Larus-Sensorbox-Firmware in Rust

Nachbau der Firmware der Larus-Sensorbox in Rust, für beide Prozessoren des Geräts:

- **STM32F407** (Hauptprozessor): Sensoren, GNSS, Navigation, CAN, NMEA, SD-Karte
- **ESP32** (Funkprozessor): WLAN, Bluetooth, Weboberfläche, Update

> **Nicht für den Flugbetrieb.** Geprüft ist alles nur am Rechner und im Simulator, noch nie auf echter Hardware.
> Kein offizielles Larus-Release. Nicht ohne eigene Prüfung auf ein Gerät spielen.

Eigener Code ist Rust. In C bleiben nur FatFs (Dateisystem der SD-Karte, mit der kleinen Brücke `glue.c`) und ESP-IDF (Unterbau des ESP32).

## Was liegt wo

Die Ordner heißen nach den Bauabschnitten, in denen sie entstanden sind.

| Ordner | Inhalt |
|---|---|
| `rust_stufe4/fw4` | **Firmware für den STM32** |
| `rust_stufe4/larus_*` | Bausteine dazu: Befehle, EEPROM, GNSS, Verbindung zum ESP32, Mikrofon, Update |
| `rust_stufe3/esp` | **Firmware für den ESP32** |
| `rust_stufe3/crates` | Bausteine dazu: Kern, Weboberfläche, Protokoll zum STM32, Vergleichsprogramme |
| `rust_stufe0/algo/larus_algo` | Rechenkern: Lage, Wind, Variometer, Navigator |
| `rust_stufe0/algo/harness` | Prüfstand: vergleicht den Rechenkern mit dem C++-Original |
| `rust_stufe0/stufe2` | Skripte und Patches, mit denen Vergleichsaufzeichnungen entstanden sind |
| `rust_stufe3/cpp`, `rust_stufe4/ref`, `rust_stufe4/host` | Vergleichsprogramme gegen das C++-Original |
| `rust_stufe4/sim`, `rust_stufe4/ci` | Läufe im Simulator Renode, Bau aller Varianten |
| `ref` | Teile des C++-Originals, nur als Maßstab für die Vergleiche |
| `ci`, `.github/workflows` | Automatische Prüfungen |

Messwerte, Befunde und offene Punkte: `rust_stufe0/ERGEBNIS.md`, `rust_stufe4/ERGEBNIS.md` und `rust_stufe4/GEGENPRUEFUNG*.md`.

## Bauen

**STM32** (braucht Rust und `arm-none-eabi-gcc` 14.3):

```sh
rustup target add thumbv7em-none-eabihf
rust_stufe4/ci/build.sh        # Ergebnis: rust_stufe4/out/*.elf und groessen.txt
```

`gesamt.elf` ist die Gesamtfirmware, die im Simulator läuft. `gesamt_usb.elf` hat zusätzlich USB (nur übersetzt, der Simulator kennt kein USB). Alle anderen Varianten sind reine Prüfvarianten und gehören nicht auf ein Gerät.

**ESP32** (braucht die Xtensa-Werkzeuge über `espup` und `ldproxy`; ESP-IDF 5.4.2 lädt der Bau selbst):

```sh
cd rust_stufe3/esp
sed -i "s#<BAU>/larus/rust_stufe3/esp#$PWD#" sdkconfig.defaults   # eigenen Pfad eintragen, nicht einchecken
ESP_IDF_TOOLS_INSTALL_DIR=global cargo build --release
```

Die genauen Schritte samt Werkzeugen stehen in `.github/workflows/`.

## Prüfen

| Ablauf | Was er prüft |
|---|---|
| `pruefstand.yml` | Rechenkern und ESP32-Bausteine gegen das C++-Original, dazu Mutantentests (absichtlich eingebaute Fehler müssen auffallen) |
| `rust_fw.yml` | Bau aller STM32-Varianten, Vergleiche für CAN, Konfiguration und EEPROM, Läufe im Simulator |
| `esp.yml` | Bau der ESP32-Firmware, Programmgröße, Stapelspeicher |

Die Abläufe starten bei passenden Änderungen auf `main` und lassen sich unter „Actions“ von Hand starten.
Die Simulatorläufe benutzen die Gerätenachbildung aus dem Repository `larus-sim-privat`.

Den Rechenkern am eigenen Rechner prüfen (ARM, also Mac oder ARM-Linux; x86 wandelt Grenzwerte anders um und zeigt deshalb Abweichungen):

```sh
cd rust_stufe0/algo
LARUS_SW=$PWD/../../ref/sw_stm32 LARUS_CXX=g++ LARUS_CC=gcc cargo run --release -p harness --features cmsis
```

Am Ende muss `GESAMT abweichende Faelle: 0` stehen.

## Herkunft und Lizenz

Abgeleitet von der Larus-Sensorbox-Firmware (larus-breeze, Copyright Dr. Klaus Schaefer). Lizenz: GPL-3.0, siehe `LICENSE` und `NOTICE.md`.
Mitgelieferte Fremdteile unter `ref` (zum Beispiel FatFs) stehen unter ihren eigenen Lizenzen, siehe die Dateiköpfe.
