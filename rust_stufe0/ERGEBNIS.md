# Rust-Roadmap Stufe 0 (Messen) + Stufe 1 (Portierung NAV bis Navigator): Ergebnis (18.12.2026)

Alles auf dem Mac gebaut (nice, cargo -j 2). Nichts auf dem Pi, nichts gepostet/gepusht.
GPL-3: `larus_algo` ist eine Bearbeitung von Klaus Schaefers Code (GPL-3.0-or-later), nur lokal.
Ordner: `/Volumes/Arbeit/bau/larus/rust_stufe0/` (`fw/` = Firmware-Skelett, `algo/` = Crate + Prüfstand).

## 1. Stufe 0: Passt Rust in 384 KB Flash?

Skelett `fw/` (Cortex-M4F `thumbv7em-none-eabihf`, Rust 1.96, embassy-stm32 0.6 für STM32F407VG,
no_std, panic=abort, opt-level=s, LTO fat). Enthält: Takt/RCC 168 MHz, **SDIO 4-Bit mit DMA**,
**bxCAN 1 Mbit/s**, **USB-OTG-FS CDC** (embassy-usb), Async-Executor, und **FatFs (ChaN, Original aus
`sw_stm32/Middlewares`, ffconf.h der Firmware: LFN=2, f_mkfs, f_printf, FASTSEEK, LOCK=4)** per FFI,
kompiliert mit arm-none-eabi-gcc 14.3 (-Os). `diskio` (disk_read/write/ioctl) ist in Rust über
die SDIO-Treiber geschrieben. Test-Glue: mount, mkfs, Datei mit langem Namen schreiben/lesen.

| Messung | Flash | RAM (.data+.bss) |
|---|---|---|
| Rust-Skelett komplett (SDIO+CAN+USB+FatFs) | **37,7 KB** (+0,5 KB .data) | **9,2 KB** |
| davon FatFs (C, mit LFN/mkfs/cp850-Tabelle) | ca. 13,6 KB | (fs 2,1 KB + FIL 2,1 KB + work 2 KB) |
| davon embassy-stm32 / embassy-usb / Executor+Time | 5,1 / 3,2 / 0,5 KB | |
| + `larus_algo` (Quaternion/Vektor/Matrix, Probeaufruf) | +10,8 KB (**48,5 KB** gesamt) | unverändert |
| Budget Chip | 384 KB | 128 KB + 64 KB CCM |
| Heute C++-Firmware | 368 KB (arm-none-eabi-size: text 298,9 + data 73,2 KB) | bss 111 KB |

Einordnung (Schätzung, NICHT gemessen):
- Aus der Symboltabelle der heutigen C++-Firmware: libc/libgcc/libstdc++ ca. 28 KB, Tracealyzer ca. 8 KB,
  eigener Code (lib/, Communication/, Drivers/Custom, Core) grob 190-230 KB, der Rest ist ST-HAL/FreeRTOS/USB-Stack.
- Die Plattform (HAL+FreeRTOS+USB+FatFs+libc) wird in Rust durch ca. 38 KB ersetzt (gemessen, ohne BLE/UART/I2C/SPI/AES/SHA-Treiber).
  Rechnet man den eigenen Code 1:1 bis 1,3x der C++-Größe und 20-40 KB für die noch fehlenden Treiber dazu,
  ergeben sich **ca. 250-330 KB**, also grob **passt es in 384 KB** und gäbe eher mehr Luft als heute (25 KB frei).
  Unsicherheit ist die Größe des umgesetzten Eigencodes (der größte Posten); echte Zahl erst nach Portierung von NAV/Communication.
- Hebel falls knapp: Hardware-`vsqrt` statt libm-sqrt, CMSIS-Sinus-Tabellen statt libm (libm-Crate kostet ca. 5-6 KB), Tracealyzer raus (8 KB), opt-level z für Kaltcode.

**Abbruchkriterium (Rust passt nicht in 384 KB) ist NICHT eingetreten.** Aber: bisher nur Compilieren/Linken,
**nicht auf Hardware getestet** (SDIO-Takt, DMA-Alignment, USB ohne VBUS-Erkennung, PLL-Werte sind aus Standardbeispielen angenommen; Quarz 8 MHz muss zur Platine passen).
Nicht gemessen: ESP32-Rust-Abbild (OTA-Partition 1,9 MB); die Roadmap-Aufgabe war hier nur STM32.

Reproduzieren: `cd fw && PATH=...:~/.cargo/bin cargo build --release -j 2` und `arm-none-eabi-size target/thumbv7em-none-eabihf/release/fw_skel`.
Stolpersteine, die es dabei gab: ffconf.h der Firmware bindet HAL/FreeRTOS-Header ein (durch leere Stubs in `fw/cinc/` ersetzt;
`COMMON`-Attribut leer); f_mkfs hat in dieser FatFs-Version ein Arbeitspuffer-Argument; embassy-usb 0.7 passt (noch) nicht zu embassy-stm32 0.6, daher embassy-usb 0.6.

## 2. Stufe 1 Einstieg: `larus_algo` + Vergleichsprüfstand

Portiert (1:1 Rechenreihenfolge, kein FMA): `vector.h` (abs, Skalar-/Kreuz-/elementweises Produkt, normalize, +,-,*Skalar),
`matrix.h` (mul, reverse_map, transpose), `quaternion.h` (normalize, to_euler, get_north/east/down/heading, rotate,
from_rotation_vector, from_euler, get_rotation_matrix, from_rotation_matrix, `*`, inverse), `euler.h`. Alles `no_std`, f32.
Nicht portiert: Filter (pt2, HP_LP_fusion, ...), Ringpuffer, Mikrofon-Analyse (weiter Stufe 1).
Eine Falle: im Original wird `theta < 1e-8` als float gegen double-Literal verglichen, das ist in Rust nachgebaut (`as f64`).

Prüfstand `algo/harness`: C++-Referenz = die **unveränderten Original-Header** (`lib/Generic_Algorithms`, Mathe-Stub
mit libm sinf/cosf/...), gebaut mit `g++-16 -std=c++17 -O2 -ffp-contract=off -fno-builtin`, per FFI aufgerufen.
Eingaben: **2000 Zufallsfälle** (gemischte Größenordnungen 1e-9..1e6, normierte und unnormierte Quaternionen, echte Drehmatrizen)
+ **46.487 Grenz-/gezielte Fälle** (0, -0, ±1, π, 1e-40 Denormale, 1e30, 3.4e38, ±Inf, NaN, EPSILON-Schwelle exakt, theta um 1e-8, Pitch ±90°).
Je Satz werden alle 24 Funktionen verglichen (48.487 Sätze × 24 Funktionen).

Ergebnis:
- **Mit System-libm (wie die C++-Referenz): 0 Abweichungen, bitgleich** (`to_bits` gleich, NaN=NaN) in allen 24 Funktionen.
- **Mutantentest** (Prüfstand wirksam?): 3 absichtliche Fehler, alle erkannt:
  Vorzeichen in `get_east` (24.011 Abweichungen), `<` statt `<=` an der EPSILON-Schwelle (330), float- statt double-Vergleich bei theta (608).
- **Mit libm-Crate (reines Rust, für die Firmware ohne CMSIS):** abweichend nur bei Winkelfunktionen:
  from_euler max 128 ULP (11.274 Fälle, nahe Null aufgeblähte relative Fehler), from_rotation_vector max 2 ULP,
  to_euler und get_heading max 1 ULP. Reine Rechenoperationen (Vektor, Matrix, Quaternion-Produkt, rotate, normalize) auch hier 0.
- **Befund:** Der erste Lauf zeigte Abweichungen (bis 128 ULP) in `from_euler`/`from_rotation_vector`. Ursache war nicht der Rust-Code,
  sondern **g++ -O2 fasst sinf+cosf zu einem `sincos`-Aufruf zusammen**, der in Apples libm andere letzte Bits liefert. Mit `-fno-builtin` sind es 0.
  Lehre: Bitgleichheit hängt an Compiler-Flags und Mathe-Bibliothek, nicht nur am Algorithmus.

Offen für Stufe 1 (nicht Teil dieses Laufs):
- Die Firmware nutzt **CMSIS `arm_sin_f32`/`arm_cos_f32`/`arm_atan2_f32`** und `my_asinf` (Core/Inc/embedded_math.h), nicht die libm.
  Für Bitgleichheit mit dem echten Gerät müssen diese (Tabellen + Interpolation) in Rust exakt nachgebaut und gegen CMSIS geprüft werden;
  hier verglichen wir nur gegen die Host-Fassung (stubs/embedded_math.h, wie die 220 Host-Tests).
- Die Rust-Seite nutzt auf dem Gerät besser `vsqrt.f32` (Hardware) statt libm::sqrtf (Software, bitgleich zu IEEE, aber größer/langsamer).
- Weitere Module (Filter, Persistent_Data, NAV), ganze .lrsx-Flüge gegen das C++-SIL.

Reproduzieren: `cd algo && cargo run --release -j 2 -p harness` (Standard = System-libm),
`--no-default-features` (libm-Crate), `--features mutant1|mutant2|mutant3` (muss scheitern). Zufall: fester Seed.

## 3. Fazit

Stufe 0: Messung positiv, kein Abbruch. Rust-Plattform 38 KB gegen heute ca. 140-170 KB C-Plattform; Gesamtpassung in 384 KB voraussichtlich, aber erst am Eigencode wirklich beweisbar.
Stufe 1: Generic Vektor/Matrix/Quaternion bitgleich zum C++-Original (Host-Mathe), Prüfstand durch Mutanten abgesichert.
Ehrliche Grenzen: keine Hardwareprobe, Plattformanteil der C++-Größe nur grob aufgeteilt, (CMSIS-Mathe ist inzwischen nachgebaut, s. Abschnitt 4), ESP32-Seite nicht gemessen.

## 4. Einheit 1 (18.12.): CMSIS-Mathe exakt nachgebaut + Geraete-Orakel

**Neu:** `larus_algo::cmsis` = `arm_sin_f32`, `arm_cos_f32` (Tabelle sinTable_f32 mit 513 Werten maschinell aus
`Math_functions/arm_common_tables.c` uebernommen, Interpolation Zeile fuer Zeile), `arm_atan2_f32` (10-Koeffizienten-Polynom + Quadranten),
`my_asinf` (fdlibm) und der Firmware-`ATAN2`-Wrapper mit Nulltrap. Schalter: Feature `cmsis` (statt libm), `fma` (siehe unten).
Lizenz: CMSIS-DSP ist Apache-2.0 (ARM), fdlibm frei, der Rest GPL-3 (Larus). Nur lokal.

### 4.1 Pruefstand gegen die C-Originale auf dem Mac (Host, `-ffp-contract=off -fno-builtin`)
Die C-Originale (`arm_sin_f32.c`, `arm_cos_f32.c`, `arm_atan2_f32.c`, `my_asin.cpp`, `arm_common_tables.c`) werden **unveraendert** uebersetzt
(nur ein Shim fuer `embedded_math.h`). `cargo run --release -p harness --features cmsis`:
- sin/cos: 148.446 Eingaben (2000 Zufall, 20.000 in +-40 rad, 100.000 beliebige Bitmuster, +-3 ULP um alle 1101 Tabellenkanten, Spezialwerte inkl. +-0, Denormale, 1e30, Inf, NaN, 2^31/2^32) -> **0 Abweichungen**.
- asin: 153.006 Eingaben (um die Schwellen 0.5, 0.975 = 0x3F79999A, 2^-27, 1.0 je +-40 ULP, |x|>1, Inf, NaN) -> **0**.
- atan2 (Status + Ergebnis + ATAN2-Wrapper): 253.480 Paare (|y/x| um 1 = Umschaltung 1/x, alle Achsen/Vorzeichen von Null, Inf, NaN) -> **0**.
- Quaternion/Euler/Vektor/Matrix (alle 24 Funktionen, 48.487 Saetze) **mit CMSIS-Mathe** gegen die C++-Referenz mit CMSIS: **0 Abweichungen**.
- Mutantentest: 4 neue Mutanten (4: Floor-Korrektur fuer negative Eingaben weg, 5: Kosinus-Versatz 0.25 -> 0.25000003, 6: eine Atan-Koeffizienten-Ziffer, 7: asin-Schwelle 0x3F79999A -> 0x3F7A0000), alle erkannt (z. B. 99.938 / 54.673 / 79.908 / 60 Abweichungen).
  Ehrlich: Schwelle nur um 1 ULP verschoben (0x3F79999B) wird NICHT erkannt - an genau dieser Zahl liefern beide asin-Zweige dasselbe Bitmuster (aequivalenter Mutant).
- Abweichung vom Original, bewusst: bei `x==NaN` oder `x==0,y==NaN` laesst `arm_atan2_f32` das Ergebnis ungeschrieben, der Wrapper gibt dann Stackmuell zurueck (UB). Rust und Referenz-Shim nehmen 0.0 an.

### 4.2 BEFUND (wichtig): die echte Firmware rechnet mit FMA - `-ffp-contract=off` ist NICHT das Geraeteverhalten
> **KORREKTUR (Abschnitt 11.1):** gilt nur fuer die CMSIS-Mathe (`Math_functions`), `arm_mat_*`, Mikrofon und NMEA. `lib/NAV_Algorithms` und die dort instanziierten Header sind in der echten Firmware mit -O0 gebaut, **ohne** FMA. Die unten beschriebenen -O3/FMA-Muster fuer NAV (Abschnitte 4.3, 7, 8, 9) gehoeren zu einem Modell, das die Firmware nicht hat; massgebend ist das O0-Orakel (11.1).

Die Roadmap-Annahme "FMA aus" stimmt fuer die heutige Firmware nicht. Beweis: `Release/sw_sensor.elf` enthaelt 229 `vfma.f32`, 84 `vfms`, 10 `vfnms`
(u. a. `arm_sin_f32` 1, `arm_cos_f32` 2, `arm_atan2_f32` 54, `my_asinf` 22). Ursache: CubeIDE baut mit `-std=gnu11 / gnu++14`, GCC-Standard dort
ist `-ffp-contract=fast`, der Cortex-M4F (fpv4-sp-d16) hat `vfma`. Nachgebaut: `arm-none-eabi-gcc 14.3 -O3 -mfpu=fpv4-sp-d16` ergibt fuer
sin/cos/atan2/asin **exakt dieselbe Befehls- und vfma-Zahl** wie die ELF (39/40/215/131).
Folge: Ein "bitgleicher" Vergleich gegen die Host-C++ (`-ffp-contract=off`) beweist NICHT Gleichheit mit dem Geraet. Gemessen gegen das Geraet
(unfused Rust) weichen z. B. sin 31.210 von 129.373 Faellen ab (max 1 ULP), Quaternion-Produkt in 46 % der Faelle.

### 4.3 Geraete-Orakel (neu): die ORIGINAL-Firmware-Dateien im QEMU
`algo/device/`: Die Firmware-Quellen (`Math_functions/*.c`, `my_asin.cpp`, die C++-Header ueber `ref.cpp`, echtes `Core/Inc/embedded_math.h`) werden mit
**arm-none-eabi-gcc 14.3, -O3, -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard** gebaut (Flags wie die Firmware) und in `qemu-system-arm -M mps2-an386 -cpu cortex-m4`
(Semihosting-Dateien) ausgefuehrt. Der Treiber liest die Eingaben, schreibt die Bitmuster, Rust vergleicht (`DEVMODE=cmp`). Einzige Aenderung gegen die Firmware:
`-ftrivial-auto-var-init=zero` (macht den uninitialisierten `result` im ATAN2-Wrapper zu 0). Ablauf komplett: `cd algo && nice zsh device/run.sh`.
Rust-Feature `fma` rechnet an den Stellen mit `libm::fmaf` (einfach gerundet), an denen GCC fusioniert. Die Muster wurden aus dem Disassembly + Orakel bestimmt:
- sin/cos: `fma(1-fract, a, fract*b)` (das ERSTE Produkt wird fusioniert, das zweite bleibt `vmul`); cos: `fma(x, 1/2pi, 0.25)`.
- atan2: jeder Horner-Schritt `fma(x, res, coef)`; asin: alle Polynomschritte, `x+x*w`, `s+s*w`, `t-w*w`, `2sr - ...`.
- Summen `a*b + c*d - e*f ...`: erstes Produkt fusioniert (zweites bleibt Addend), jedes weitere Produkt fusioniert; Skalar-/Matrixprodukte als fma-Kette.
- Ausnahme (Befund aus dem Disassembly): Produkte, die der Compiler per CSE zwischen mehreren Ausdruecken teilt (z. B. `e0*e0..e3*e3` in `to_euler`, roll+yaw), werden NICHT fusioniert.
Ergebnis `cargo run -p harness --features cmsis,fma` mit `DEVMODE=cmp`: **129.373 Math-Eintraege** (je sin, cos, asin auf zwei Argumenten, atan2, ATAN2) und
**23.780 Quaternion/Vektor/Matrix-Faelle x 24 Funktionen (2000 Zufall + 4000 Fluglagen + Grenzfaelle): 0 Abweichungen, bitgleich zum Geraetecode.** Orakel-Mutanten (5, 6) werden erkannt (99.400 / 32.129).
Vorgehen/Lehre: erster Versuch hatte 165.465 Abweichungen, einzige echte Fehlerquelle war die Fusionierung; zweite Runde nur `to_euler` (CSE, s. o.).
Grenzen: (a) das Muster gilt fuer die Funktionen so, wie sie in `ref.cpp` einzeln uebersetzt sind; wenn GCC sie in der Firmware in groessere Funktionen inlined (AHRS etc.), kann sich die CSE/Fusion
anders ergeben -> beim Einbau muss das gegen die ganze Firmware nachgeprueft werden (Renode/ELF). (b) QEMU-VFP und echter Chip koennen bei Sonderfaellen (Denormale/FPSCR) abweichen, nicht auf Hardware geprueft.
(c) Der Wurzel-Aufruf ist host `sqrtf`; auf dem Chip `vsqrt.f32` (beide IEEE, gleich).
(Ueberholt durch 11.1: NAV laeuft -O0 ohne FMA; keine Entscheidung mehr offen.) Rust kann beides - bitgleich zur bestehenden Firmware (`fma`) oder, mit `-ffp-contract=off` auch in der C++-Firmware, reproduzierbar auf PC und Chip.

## 5. Einheit 2 (18.12.): Rest von Generic_Algorithms (13 Module) mit Host- UND Geraete-Pruefstand

`larus_algo::filters` (float-Fassungen): **pt2** (inkl. der double-Zwischenrechnung in `tune`, SIN ueber die CMSIS-Tabelle), **HP_LP_fusion**, **RingBuffer**,
**boxcar_averager**, **delay_line**, **differentiator**, **integrator**, **slope_limiter**, **accumulating_averager**, **trigger**, **mean_and_variance_finder**,
**RMS_rectifier**, **linear_least_square_fit**. Die C++-Referenz (`harness/cpp/filters_ref.cpp`) bindet die ORIGINAL-Header ein; Zustandsmaschinen werden mit
64-Float-Eintraegen getrieben (60 Eingabewerte, Parameter, Ereignisse wie tune/settle/reset/set_used_length mitten im Strom).
- Eingaben je Modul 2.200 (gemischt: 30 % Zufall in Mischgroessen, 40 % +-10, 20 % 0..1, 10 % Sonderwerte 0/-0/1e30/Denormal/Inf/NaN; pt2: Grenzfrequenzen 0, 0.0001, 0.49, NaN, 0..0.6), zusammen **28.600 Eintraege x 60 Schritte**.
- **Host (g++-16, `-ffp-contract=off -fno-builtin`): 0 Abweichungen.** Geraete-Orakel (QEMU, Firmware-Flags, FMA-Kontraktion): nach Anpassung **0 Abweichungen**.
- Fehler waehrend der Arbeit (ehrlich): (1) `delay_line` fehlte zunaechst `*ptr = right` (ich hatte den Header gefiltert gelesen) - der Pruefstand zeigte sofort 2.200/2.200 Abweichungen, danach 0. (2) Geraet: `RMS_rectifier` und `linear_least_square_fit`
  wichen ab (2.060 bzw. 1.440). Ursache FMA-Kontraktion: bei `accu *= 1-ff; accu += SQR(in)*ff` fusioniert GCC das ERSTE Produkt (`accu*(1-ff)`) in die Addition; bei `evaluate()` ist `inv_n*sum_y` ein von zwei Ausdruecken geteiltes
  Produkt (CSE), `a = sum_y*inv_n - b*x_mean` fusioniert dann nur `b*x_mean`. Beides nachgebaut -> 0.
- Mutanten 8-10 (pt2-Koeffizient b2->b1, trigger `<`->`<=`, LSQ-Mindestanzahl 3->4): erkannt mit 2.196 / 5 / 1.507 Abweichungen.
- Nicht portiert / nicht geprueft: `microphone_analysis` (Audiopfad, ca. 470 Zeilen, eigene Einheit), `scoped_lock.h` (Mutex = Plattform), die **Vektor-Instanziierungen** (`pt2<float3vector>`, `integrator<float,float3vector>`,
  `delay_line<float3vector,..>`, `accumulating_averager<float3vector>`) und `linear_least_square_fit<double>`. Die Vektorfassungen laufen ueber die schon geprueften Vektoroperatoren, aber die FMA-Muster dort (Inlining der Operatoren) sind NICHT geprueft.
- Reproduzieren: `cargo run --release -j 2 -p harness --features cmsis` (Host), `nice zsh device/run.sh` (Geraet, ca. 2-3 min).

## 6. Einheit 3: Persistent_Data, ascii_support, NMEA (18.12.)

**Persistent_Data** (`persistent.rs`: CRC16, Record-Formate, flexible_log_file, EEPROM-Dateisystem `EepromFs`). Nur Host-Pruefstand (reiner Ganzzahlcode, kein FMA-Thema): 346.523 Pruefungen (CRC16 200k+, Log-Datei 20k, 6000 EEPROM-Szenarien), 0 Abweichungen. Mutanten 11/12/13: erkannt (5.189 / 432 / 536).

**ascii_support** (`ascii.rs`, 8 Funktionen) und **NMEA** (`nmea.rs`: Pruefsumme, angle_format, RMC, GGA, PLARD/B/A/W/V/S): je 2200 Zufalls-/Randfaelle pro Funktion, Host 0 und Geraete-Orakel (QEMU, FMA) 0 Abweichungen, zusammen 68.200 Eintraege (mit den Filtern). Mutanten 14 (NMEA RMC) / 15 (my_ftoa): erkannt (1.093 / 1.554 Faelle). Ohne cmsis-Feature ebenfalls GESAMT 0.

**Ehrliche Grenzen**
- EEPROM-Test: nach Beschaedigung oder Loeschen muss neu angehaengt werden, sonst liest das Original bei einem registrierten Knoten der Groesse 0 ueber das Ende (UB). `initialize_memory_area` behaelt eine veraltete Registry.
- Nicht portiert: `format_NMEA_string_fast/slow` (brauchen Zustandsvektor/AHRS-Typen), microphone_analysis, scoped_lock, Vektor-Instanziierungen, `linear_least_square_fit<double>`, `persistent_data.cpp/.h` (Parametertabelle), CAN_output.
- `persist_ref` laeuft nur auf dem Host. Die Bibliothek nutzt `alloc` (Vec); fuer Firmware ohne Allocator muesste das umgeschrieben werden.
- FMA-Muster gelten fuer die Funktionen einzeln uebersetzt; Inlining in der vollen Firmware kann CSE/Fusion aendern. QEMU ist kein Chip; nichts auf echter Hardware getestet.
- Offene Entscheidung: C++ mit `-ffp-contract=off` bauen oder den `fma`-Modus bitgleich zur bestehenden Firmware halten.

## 7. Einheit 4a (18.12.): NAV_Algorithms Teil 1 - atmosphere, air_density_observer, Kalman x4, variometer

Neu: `larus_algo::nav_basic` (`no_std`, **ohne alloc**; ca. 480 Zeilen). Portiert: `atmosphere_t` (inkl. der im Original ungenutzten privaten Feuchte-Funktionen
`calculateSaturationVaporPressure/GasConstantHumAir/AirDensity`), `air_density_observer_t` (mit `linear_least_square_fit<int64_t,double>`: Summen in int64, Auswertung in double,
`n - TWO` in float, ganzzahliges `sum_x / n` - alles wie im Original), `KalmanVario`, `KalmanVario_PVA`, `Kalman_V_A_observer`, `Kalman_V_A_Aoff_observer`, `variometer_t`
(100-Hz-Update, GNSS-Verfuegbarkeitszaehler, Reset, alle Getter). Rechenreihenfolge 1:1; `fm` = a*b+c (Feature `fma`: einfach gerundet).
Prueffall-Formate: 256 Floats rein/raus (`harness/cpp/nav_ref.cpp` = C++-Referenz mit den **unveraenderten** NAV-Originaldateien, `harness/src/nav.rs`).
Messfolgen (Hoehenprofil, Druck, Rauschen) und Variometer-Eingaben werden aus wenigen Parametern erzeugt (Ganzzahl-Hash, exakte Float-Schritte, auf Host und Geraet bitgleich).

| Modul | Eintraege | Inhalt je Eintrag |
|---|---|---|
| atmosphere | 4.000 | 20 Funktionen/Zustaende (Dichte, TAS/IAS, Druckhoehe `powf`, Feuchte, update_density mit Offset/Steigung/Clamp) |
| air_density_observer | 1.500 | bis 24.000 Messschritte (Boden-Refresh, Steigflug, Dreieckprofil), direkt am Beobachter (500) bzw. ueber atmosphere (1.000); 326/500 bzw. 416/1000 mit gueltiger Messung |
| Kalman (4 Modelle) | 4.000 | 2.050 Schritte je Fall, Resets, Sonderwerte (NaN/Inf/1e30) |
| variometer | 1.500 | bis 3.000 Schritte (30 Zwischenstaende x 8 Groessen + 5 Endwerte), TAS-Spruenge, GNSS-Ausfall, Spike, Reset; 1.478/1.500 erreichen den GNSS-Zweig |

Ergebnis: **Host (`-ffp-contract=off`): 0 Abweichungen. Geraete-Orakel (arm-none-eabi-g++ 14.3 -O3, QEMU, FMA-Kontraktion): 0 Abweichungen** in allen 11.000 Eintraegen.
FMA-Befunde dieser Einheit (aus Abweichungen + Disassembly):
- `get_std_density`: `((c1*h)*h - c2*h) + c3` - NICHT `h*h*c1`; im air_density_observer dagegen `((r*r)*c1) - (c2*r) + c3` (andere Klammerung im Original!).
- `calculateGasConstantHumAir`: GCC verschmilzt `1 - var1` mit `var1 = q*0.378` zu `vfms` (var1 wird nicht einzeln gerundet) - nur 13 von 4.000 Faellen wichen im letzten Bit ab, erst das Orakel zeigt es.
- Kalman/Variometer: Muster `fma(g1, ia, fma(g0, ix, x_est))` und Summen `a*a+b*b+c*c` = `fma(c,c,fma(a,a,b*b))` stimmten auf Anhieb.
- `powf` (Druckhoehe): Host = System-powf (wie Referenz), Geraet = `libm::powf` (ARM-optimized-routines wie newlib): bitgleich, 0 Abweichungen.
  **KORREKTUR (Abschnitt 12):** falsch. Newlib hat `__ieee754_powf` (Sun-fdlibm, mit FMA gebaut), nicht die ARM-optimized-routines; in 880.000 Druckwerten weicht `libm::powf` in 346 Faellen um 1 ULP ab. Die 4.000 Eintraege haben diese Stellen nicht getroffen.
Mutanten 16-22 (Kalman-Gain, `>` -> `>=` an der GNSS-Schwelle, float- statt ganzzahlige Mittelung, Exponent 0.1902633, **FMA-Mutante (nur auf dem Geraet erkennbar: 961/1.394 Faelle, Host 0)**, TAS-Sprungschwelle 12, Dichte-Clamp 1.51):
alle erkannt (993 / 1.478 / 739 / 45 / 961+1.394 / 69-70 / 403 Faelle).
Ehrlich: ein erster Gain-Mutant (Aenderung unterhalb der f32-Aufloesung) war ein aequivalenter Mutant und wurde durch einen echten ersetzt. `signal_logger_event` wird als Rueckgabewert 0x100/0x200 modelliert; der Zweig `density_slope != 0` (0x200) ist im Original unerreichbar (der Beobachter setzt die Steigung nie).
Grenze: die Reihenfolge der Einzelfunktionen wurde als einzeln uebersetzte Einheiten geprueft (`atmosphere.cpp` etc. je eigene Uebersetzungseinheit wie in der Firmware); Inlining ueber Dateigrenzen (LTO ist in der Firmware nicht an) wurde nicht untersucht.
Reproduzieren: `cd algo && cargo run --release -j 2 -p harness --features cmsis` (Host), `zsh device/run_nav.sh` (Geraet, ca. 1 min), Mutanten `MUTS="mutant16 ..." zsh /tmp/mutnav.sh`-Muster (siehe `mut.sh`).

## 8. Einheit 4b (18.12.): AHRS + compass_calibrator_3D (ohne calculate()) mit Host- und Geraete-Pruefstand

Neu: `larus_algo::nav_ahrs` (`no_std`, ohne alloc; ca. 610 Zeilen): `AHRS_type` komplett (Konstruktor/tune, `update` mit allen Pfaden: `update_compass`, `update_diff_GNSS`, `update_blind`,
`update_experimental`, `update_attitude`, `handle_magnetic_induction`/`filter_magnetic_induction` mit Offline-Kompass-Lernen, Kreisflug-Zustandsautomat, `attitude_setup`, `set_from_euler`, Getter),
`DelayLineV3` (Verzoegerungsleitung der GNSS-Beschleunigung/-Kurs) und `compass_calibrator_3D_t` (Sektorsammlung, `learn`, `calibrate`, `set_current_parameters`).
Die `calculate()`-Methode des Kalibrierers (Matrixinversion ueber `arm_mat_*`) ist NICHT portiert: der Organizer stoesst sie ueber `trigger_compass_calibrator_3D_calculation` an;
im Test wird der Aufruf als Zaehler (`trigger_calls`) modelliert und verglichen.
Pruefstand: 500 AHRS-Faelle (`nav.ahrs`) mit je 1.500-2.600 Schritten zu 10 ms, 6 Zwischenstaenden x 40 Groessen (Euler, Quaternion, NAV-Beschleunigung/-Induktion, Korrekturen, Integrator,
Kreisflug-Zustand, Mittelwerte, Kompass-Zaehler). Abdeckung: 346/500 erreichen CIRCLING, 322 lernen Sektoren (320 extern), 83 loesen die Kalibrierberechnung aus, 390 mit D-GNSS-Kursabweichung, alle 500 mit endlichen Ausgaben.
Gelaufene Konfigurationen: GNSS-Konfiguration 0-3, Antennenwerte (auch NaN), Start per `attitude_setup`/`set_from_euler`/Standard, ext. Magnetometer ein/aus, GNSS-Beschleunigung/Referenz ungueltig, Kurven rechts/links.

Ergebnis: **Host (`-ffp-contract=off`): 500/500 ohne Abweichung. Geraete-Orakel: 0 Abweichungen in 428 Faellen** (die 72 Faelle mit `update_experimental` sind auf dem Geraet ausgenommen: die Methode ist in der Firmware
auskommentiert (`//update_experimental` in `AHRS::update`) und rechnet `cross*0.005` in double; sie wird nur gegen den Host geprueft).

Der Weg dorthin brauchte ca. 12 Bisektionslaeufe; die FMA-/CSE-Befunde (alle aus Abweichung + Disassembly der Firmware-Flags, nicht geraten):
- **Inlining aendert die Kontraktion.** Dieselbe Formel (`get_rotation_matrix`, `to_euler`) wird je nach Aufrufer verschieden uebersetzt: in `update_attitude` sind die vier Quadrate gemeinsame Teilausdruecke
  (einzeln gerundet, `2*(s0+s1)-1` ungefused), `e1*e3`/`e0*e2` ungefused (`m02/m20 = 2*(p13 +- p02)`), bei `(e1e2, e0e3)` und `(e2e3, e0e1)` wird je ein Produkt fusioniert, und `to_euler` nutzt dieselben Produkte
  (`roll = atan2(2*fma(e2,e3,e0*e1), ((s0-s1)-s2)+s3)`). In `attitude_setup`/`set_from_euler` dagegen sind die Quadratsummen fusioniert (`fma(e0,e0,e1*e1)`), nur `m02/m20` bleiben ungefused.
  Die in Einheit 1 einzeln getestete `get_rotation_matrix` ist also fuer den Einsatz in der Firmware NICHT bitgleich (genau die Grenze aus Abschnitt 6) - nav_ahrs.rs enthaelt drei Varianten.
- `cross_acc_correction` in `update_compass`: das ERSTE Produkt bleibt gerundet, das ZWEITE wird fusioniert (`fma(-nE, gN, nN*gE)`); in `update_diff_GNSS` dagegen umgekehrt (`fma(gE, nN, -(nE*gN))`). Gleicher Quelltext, anderes Ergebnis.
- `update_blind`: `mag_correction_nav *= 10; nav_correction += mag_correction_nav` wird zu `fma(mag, 10, nc)` (Produkt fusioniert), `nav_correction[DOWN] = mag[DOWN]*10`.
- `gyro_correction + gyro_integrator*I_GAIN` = `fma(gi, I_GAIN, gc)`; `gyro_correction*P_GAIN` bleibt vor der Integratoraddition gerundet; `SQR(a)+SQR(b)+SQR(c)` = `fma(c,c,fma(a,a,b*b))`.
- Die Tiefpass-Rekursion (`pt2`) verstaerkt ein 1-ULP-Fehler im Eingang bis in die 6. Stelle (turn_rate 17 ULP): kleinste Muster-Abweichungen werden erst nach hunderten Schritten sichtbar. Darum lauft die Bisektion ueber
  die Umgebungsvariable `NAVBISECT=beginn,schrittweite` (waehlt die Zwischenstaende) - Skripte in `scripts_nav/`.
Mutanten 23-28 (Integrator-Update ausgelassen, `cross_acc`-Muster, `update_blind`-Muster, `m02` fusioniert, D-GNSS-Verzoegerung +1, `SQR`-Summenreihenfolge):
alle erkannt - Host/Geraet: 498/426, 0/188, 0/80, 0/400, 250/214, 0/238 Faelle. **Vier davon (24/25/26/28) sind reine FMA-Mutanten: der Host-Test sieht sie nicht, nur das Geraete-Orakel.**

## 9. Flugnachbildung (Modulebene, 18.12.)

Aufbau: `algo/device/run_flight.sh`. Eingabe: der von Renode erzeugte Synthetikflug `renode_sim/larus/fluege_sensor/synthetisch_sensoren.csv` (100 Hz, 10.471 Abtastwerte = 104,7 s: Stand, Rollen, Beschleunigen auf ca. 30 m/s TAS bis 554 Pa
Staudruck, Hoehenaenderung 88.395-97.773 Pa; Achsen z-oben/y-links -> vorn/rechts/unten umgerechnet, nur Vorzeichen). Je 10-ms-Schritt: `atmosphere` (Druck, Druckhoehe, TAS aus Staudruck, Dichte) -> `AHRS::update`
(Stand = `update_compass`, ab TAS>0 = `update_blind`; ohne GNSS) -> `variometer::update_at_100Hz` (nur Druckvario). 24 Ausgabegroessen je Schritt, in C++ (QEMU Cortex-M4F, Firmware-Flags) und in Rust (Feature `fma`).

| Vergleich | abweichende Werte (von 251.304) |
|---|---|
| **Rust (fma) gegen Geraete-Orakel** | **0** |
| Rust (ohne fma) gegen Host-C++ (`-ffp-contract=off`) | 0 |
| Geraet gegen Host-C++ (Wirkung der FMA-Kontraktion allein) | 192.336 (76 %) |

Das Rust-Port ist also ueber den ganzen Flug **bitgleich zum Firmware-Code**, wenn man die FMA-Kontraktion mitrechnet, und bitgleich zum Host-C++, wenn man sie weglaesst. Aussagekraft der dritten Zeile: wer die Firmware
und eine Nachbildung ohne FMA vergleicht, sieht nach 100 s ein "Rauschen" von bis zu 1,1e-6 rad in Roll (6e-5 Grad), 2,4e-6 rad im Kurs, 3e-6 rad/s in der Drehrate, 2,6e-3 m/s im Druckvario (der Wert gehoert zu einer 1-ULP-Aenderung der Druckhoehe um 2,7e-3 m bei rund 1.000 m), Beschleunigung 8e-6 m/s2 - physikalisch unerheblich, aber nie 0 (relativ bis 1e-1 bei Werten nahe 0, z. B. gyro_corr0;
ob die Abweichung ueber laengere Fluege waechst, wurde nicht untersucht). Der Kreisflug-Zustand ist identisch.
Das erklaert auch, warum eine ULP-Toleranz beim Vergleich Firmware gegen Port nicht noetig ist, solange der FMA-Modus bitgleich nachgebaut wird.

> **Einordnung (Abschnitt 11.1 und 13.2):** Diese Flugnachbildung rechnete NAV mit FMA-Mustern (-O3). Die echte Firmware baut NAV mit -O0 ohne FMA; die dritte Zeile beschreibt deshalb nur den Unterschied zwischen zwei Modellen, nicht Rust gegen echte Firmware. Die offene Frage, ob die Abweichung ueber laengere Fluege waechst, ist in 13.2 beantwortet: nein (95 min, 2,66 h echte Daten).

## 10. Ehrliche Grenzen (Einheit 4)

- **(Stand Einheit 4; ueberholt, siehe 11 und 15)** Nicht portiert war: `compass_calibrator_3D::calculate()`, `earth_induction_model`, `sensor_orientation_setup`, `navigator`, `wind_observer`, `soaring_flight_averager`, `airborne_detector`,
  `gyro_gain_adjust` - alle inzwischen portiert; nur `organizer` fehlt. Ein Replay des echten Navigator-Pfads (GNSS-Fix, Wind, Thermik) ist deshalb nicht moeglich; die Flugnachbildung testet atmosphere + AHRS + Druckvario auf Modulebene ohne GNSS.
- **(ueberholt, siehe 13.2)** **Kein echter Flug**: auf dem Mac liegt keine .f37-Datei, aber `.lrsx.f124`-Mitschnitte eines echten Fluges (13.06.2026); damals nicht benutzt: die vorhandenen `.lrsx` (A_basis/G1_gnss/V1_sensor) sind Renode-Erzeugnisse (6 MB), `sw_tools/flight_player`/`sensor_data_analyzer` sind nicht gebaut. Verwendet wurde der
  synthetische Sensorflug; GNSS-Pfade (`update_compass` mit gueltiger GNSS-Beschleunigung, `update_diff_GNSS`, Kreisflug-Lernen) sind nur durch die 500 Zufallsfaelle abgedeckt, nicht durch den Flug.
- `update_experimental` ist nur gegen den Host geprueft (siehe oben).
- Die FMA-Muster gelten fuer die hier benutzte Compilerversion und -flags (arm-none-eabi-g++ 14.3 -O3 -mcpu=cortex-m4); die Firmware nutzt ihre eigene Toolchain-Version; eine andere GCC-Version oder LTO kann die Kontraktion aendern.
  Die Testumgebung (`nav_dev_stub`) ersetzt Systemkonfiguration/EEPROM/Logger; QEMU ist kein Chip.
- Der Quelltext fuer Test, Mutanten und Skripte liegt unter `algo/` und `scripts_nav/`; nichts wurde veroeffentlicht oder gepusht.

## 11. Einheit 5 (18.12.): earth_induction_model, sensor_orientation_setup, calibrator `calculate()`, Wind/Averager/Airborne/Gyro-Gain, Navigator

### 11.1 BEFUND (korrigiert Abschnitt 4.2, 8, 9, 10): NAV_Algorithms ist in der echten Firmware mit -O0 gebaut, FMA gibt es nur in der CMSIS-Mathe
Die `.cproject` (Konfiguration Release) baut die Ordner `lib/NAV_Algorithms`, `Drivers/Custom`, `Core`, `Communication`, `Tracealyzer`, `CMSIS_RTOS` mit **-O0**; global ist -O3.
Beleg im fertigen `Release/sw_sensor.elf`: `setup_compass_calibrator_3d` ist -O0-Code (Frame-Pointer r7, nicht eingebettete Aufrufe). Zaehlung der `vfma/vfms`-Befehle je Funktion im ELF:
nur `arm_atan2_f32` 54, `my_asinf` 26, `arm_mat_inverse_f32` 4, `arm_mat_mult_f32` 2, `arm_cos_f32` 2, `arm_sin_f32` 1, Mikrofon-Analyse, `powf`/libm, NMEA/CAN-Ausgabe.
AHRS, atmosphere, variometer, Kalman, quaternion/vector/pt2 enthalten **keinen einzigen** `vfma`. Folge:
- Das "-O3-Geraete-Orakel mit FMA-Mustern" fuer NAV (Abschnitte 4.3, 7, 8, 9) entspricht NICHT der echten Firmware. Die Aussage in 4.2 "die echte Firmware rechnet mit FMA" gilt nur fuer `Math_functions` (CMSIS sin/cos/atan2, `my_asinf`), `arm_mat_*`, Mikrofon und NMEA.
- **Das treue Modell ("o0")**: NAV-Code und die dort instanziierten `Generic_Algorithms`-Header OHNE Fusion (`a*b+c` getrennt gerundet), nur CMSIS-Mathe und `arm_mat_*` fusioniert (-O3). Rust-Feature `o0` (zusaetzlich zu `cmsis,fma`); `fm` fusioniert nur noch mit `fma && !o0`, neue Funktion `fmc` fuer CMSIS-Code.
- Treues Orakel: `NAVTAG=_o0 NAVOPT=-O0 NAVFEAT=,o0 zsh algo/device/run_nav.sh` (arm-none-eabi-g++ 14.3 -O0 fuer NAV-Quellen und Treiber, `arm_mat_*.c`/`Math_functions` -O3, QEMU mps2-an386 Cortex-M4, ca. 2,5 min).
- Die alte Entscheidung "C++-Firmware auf -ffp-contract=off oder Rust mit fma" ist damit fuer NAV gegenstandslos: Die Firmware rechnet dort ohnehin ohne Fusion; ein Rust-Port ohne FMA ist (ausser Mathe/arm_mat) das **treue** Modell. Alle fruehen Einheiten (AHRS, Kalman, Variometer, atmosphere, air_density) stimmen im -O0-Orakel ebenfalls 0 Abweichungen (16.380 Eintraege in einem Lauf).
- Wichtiger Randbefund: bei -O3 zeigte das Orakel fuer `setup_compass_calibrator_3d` ein Strict-Aliasing-Artefakt (`retrieve_data` schreibt ein float ueber `uint32_t*`; Roll/Nick/Gier lesen sich als 0). Das tritt im echten Build (-O0) nicht auf.

### 11.2 Portiert und geprueft
`algo/larus_algo/src/`: `earth_table.rs` (erzeugt aus `earth_induction_table.inc`, 37x73x3 i16), `armmat.rs` (`arm_mat_trans/mult/inverse` wie CMSIS, Gauss-Jordan mit Pivotsuche, fusionierte Ketten),
`nav_misc.rs` (`earth_induction_model`, `sensor_orientation_setup` mit Flash-Parameterdatei: Orientierung setzen, drehen, `rotate_stored_compass_calibration`, `wing_tilt_is_sufficient`),
`nav_ahrs.rs` (`compass_calibrator_3D::calculate()` samt Plausibilitaet, 2. Runde, externer Kalibrierer), `nav_wind.rs` (`wind_observer`, `soaring_flight_averager` fuer 4 Instanziierungen, `airborne_detector`, `gyro_gain_adjust` mit `linear_least_square_fit<double>`, `pt2`/`accumulating_averager` fuer Vektoren), `nav_navigator.rs` (Abschnitt 13).
Pruefstand: `algo/harness/cpp/nav2_ref.cpp` (C++-Referenz, Originaldateien unveraendert, Neuanlage-Helfer `fresh()` wegen `-flifetime-dse`), `harness/src/nav2.rs` (Eingaben/Ausgaben), `device/build_nav.sh` + `run_nav.sh` (Geraete-Orakel).
Eintraege (Host UND Geraet, je Zufall + Grenzfaelle): calculate 700, earth_induction 500 (63 Auswertungen je Eintrag), sensor_orientation 2000 (Modi 0-3 mit echter Flash-Datei), wind_observer 500, soaring_averager 800, airborne_detector 300, gyro_gain_adjust 80, navigator 300; zusammen mit Einheiten 4: **16.680 Eintraege**.
Abdeckung (Host-Lauf): calculate 270 Erfolge von 700 (281 mit 2./3. Runde, 101 Orientierungsstandard, 54 extern); Wind 430 mit Kreisflug-Ausgabe, 431 mit Korrektur, 167 mit `tune`; soaring 400 mit vollem Kreis; airborne 242 mit Landung; gyro 31x `calculate`, 33x Gain; sensor_orientation Setup-Erfolg 436/2000, 107 Rotationen mit Aenderung.

Ergebnis:
- Host (`cargo run --release -p harness --features cmsis`): **GESAMT 0 Abweichungen** (inkl. Persistent_Data 346.523 Pruefungen, Direkttest der Mathe).
- Altes O3-Orakel: earth_induction 500/0, calibrator_calc 700/0 (die geratenen `arm_mat`-Muster stimmen), sensor_orientation 561 Abweichungen = Strict-Aliasing-Artefakt + 1-ULP-Muster von `from_euler`, in der echten Firmware nicht vorhanden (siehe 11.1).
- **Treues O0-Orakel: alle Einheiten 0 Abweichungen**, Ausnahme Navigator (Abschnitt 12, `powf`).

## 12. BEFUND: `powf` der Newlib ist nicht `libm::powf` - bis 1 ULP, 0,04 % der Druckwerte
Das treue O0-Orakel hat im Navigator-Test genau einen Eintrag (von 300) mit Abweichung (3052 ULP in `vario`), alle uebrigen Eintraege und Einheiten sind 0. Eingrenzung (Kopien des Eintrags mit
verschiedenem Schnappschuss-Abstand plus ein Debug-Schnappschuss mit Variometer-Innenwerten, `NAVBISECT=14,219`): zuerst weicht `get_negative_pressure_altitude()` (= `44330.77f*(powf(p/101325, 0.1902632f)-1)`) in einem einzelnen Schritt um 2,7e-3 m ab; das ist genau **1 ULP von `powf`** mal 44330 m.
Der Druckvario-Differenzierer gibt die Stufe weiter.
Direkttest (`algo/device/driver_pow.c`, QEMU, Newlib `__ieee754_powf` aus Arm GNU 14.3, 880.000 Eingaben p = 1000 + k*0,125 Pa): **346 Abweichungen gegen `libm::powf` (0,04 %), max 1 ULP.**
Der bisherige Satz in Abschnitt 7 ("libm-Crate = ARM-optimized-routines-powf, wie newlib: bitgleich") ist damit **falsch**: die Firmware linkt die alte Sun-fdlibm-Variante (`__ieee754_powf`, nicht `sf_pow`), und die 4.000 atmosphere-Eintraege haben diese Stellen nur nicht getroffen.
`__ieee754_powf` enthaelt im ELF 31 `vfma/vfms` (Newlib ist mit FMA-Kontraktion gebaut).
Auswirkung: Druckhoehe bis 1 ULP von `powf` (bei 4.000 m Hoehe ca. 2,7e-3 m), im Druckvario ein kurzer Ausschlag in der Groessenordnung 1e-3 m/s; nur der Druckvario-Zweig, GNSS-Wege und Winkel sind nicht betroffen.
**ERLEDIGT (18.12., Abschnitt 17.1: powf exakt, 2,88 Mio. Eingaben, 0 Abweichungen).** Urspruenglicher Plan: `ef_pow.c` exakt (mit den 31 fusionierten Stellen) in Rust nachbauen. Quelle: Newlib `newlib/libm/math/ef_pow.c` (Stand Sept. 2024, mit `issignalingf_inline`); Befehlsstrom des Quellcodes bei `-O2 -fno-builtin` kam der Bibliothek nahe, war aber nicht deckungsgleich
(492 vs. 490 Befehle). Der Abgleich der selbst uebersetzten Variante gegen die Bibliothek im QEMU wurde in dieser Sitzung von der Berechtigungspruefung abgelehnt und nicht wiederholt. Alternative: `powf`-Eingaben der Firmware sind Druckwerte mit 0,125-Pa-Raster; eine Tabelle des Geraete-`powf` wuerde exakt reichen (880.000 Werte).

## 13. Navigator und Flugwiedergabe mit echten Flugdaten

### 13.1 `navigator_t` (Rust: `nav_navigator.rs`)
Portiert: `update_at_100Hz` (TAS-Rate, Referenzbeschleunigung ohne GNSS, AHRS-Update, Wind-Beobachter, Variometer), `update_GNSS_data`, `update_at_10Hz` (Airborne-Kriterien, Dichte, Landungserkennung), `update_pitot`, `update_pressure`, `report_data` (alle nicht-DEVELOPMENT-Felder), `tune`, `get_system_error_condition` & Co. Pruefstand: die ORIGINAL-`navigator.cpp` (ohne Aenderung) in C++-Referenz und Geraete-Orakel.
Eingabe: synthetischer Strom aus Druck, Pitot, GNSS (10 Hz, Zeitstempel, Ausfaelle, D-GNSS-Kurs), IMU 100 Hz mit Kurven, Landung, Pitot-Spitze/Unterlauf/Rampe/Ausfall, Druck-Ungueltig; 6 Schnappschuesse mit je 38 Werten. 300 Eintraege, 600-4.000 Schritte (bis 40 s).
Abdeckung: 158 mit "in der Luft", 62 mit Kreisflug, 14 mit Landung, 239 mit Wind, 200 mit schlechter Geschwindigkeitsgenauigkeit, 55 fehlerfrei in der Luft.
Ergebnis: **Host 0 Abweichungen; Geraet (O0) 1 Abweichung = `powf` (Abschnitt 12), sonst 0.**

### 13.2 Flugwiedergabe mit echten Larus-Daten (Aufgabe 4)
Quelle (nur gelesen): `/Volumes/Mac-Extern/Downloads_2026-11-17/260613_072257/logger/*.lrsx.f124` (Wellenflug 13.06.2026, gleiche Daten wie in der Memory "Larus-Logs"). Eine echte `.f37` liegt nicht auf dem Mac. Die `.f124`-Dateien enthalten Rohsensoren (acc, gyro, mag, ext. mag, Pitot, statischer Druck), GNSS (Geschwindigkeit, Hoehe, Zeit, D-GNSS-Kurs, Fix-Typ) UND die Ausgabe der echten Firmware (IAS, TAS, Vario, Wind, Lage, ...) mit 100 Hz.
`replay/extract.py` zieht die Spalten in eine Doppelfloat-Tabelle (`replay/*.f64`, nicht im Git); `algo/harness/src/bin/replay.rs` speist Rust-Navigator und (`replay_ref.cpp`) die Original-`navigator.cpp` mit denselben Saetzen (Druck, Pitot, neuer GNSS-Satz bei Zeitaenderung, 100-Hz-Update, alle 10 Saetze 10-Hz-Update + Ausgabe).
sw_tools `sensor_data_analyzer`/`flight_player` wurden nicht gebaut (Linux-Binaer bzw. Qt/Python-Programm); der eigene Treiber ersetzt sie fuer den Navigator-Pfad.
Drei Mitschnitte: 080609 (569.419 Saetze = **94,9 min**), 062618 (272.056 = 45,3 min), 094159 (116.935 = 19,5 min); zusammen 958.410 Saetze = 2,66 h, 95.839 Ausgaben x 40 Werte.

**Rust (ohne Fusion) gegen die Original-C++-`navigator.cpp` auf dem Host: bitgleich, 0 Abweichungen in allen 3 Fluegen** (alle 40 Ausgabegroessen, jedes 10. Satz).

**FMA/Mathe-Modell ueber die Flugdauer.** Zweiter Lauf mit dem Geraetemodell (`cmsis,fma,o0`: CMSIS-Mathe fusioniert, `libm::powf`) gegen das Hostmodell (nichts fusioniert, System-`powf`). Der Unterschied beider Modelle - FMA in `sin/cos/atan2/asin`/`arm_mat` plus der `powf`-Unterschied aus Abschnitt 12 - bleibt
**ueber 95 min flach**; die Maxima je 10-min-Block steigen nicht an (Block 2 bis 10, Flug 080609):

| Groesse | max |Diff| ueber 95 min | je 10-min-Block (Bereich) |
|---|---|---|
| Lage roll / pitch / yaw | 5,7e-7 / 1,0e-6 / 3,0e-6 rad | roll 3e-8..5,7e-7, yaw 3,0e-7..3,0e-6 |
| Quaternion q0..q3 | bis 1,5e-6 | 7e-9..1,5e-6 |
| TAS | 1,9e-3 m/s | 9e-4..1,9e-3 (Ursache nicht einzeln aufgeschluesselt) |
| ground_track | 2,4e-7 rad | 1,2e-7..2,4e-7 |
| Vario / Vario-Mittel (nach Einschwingen) | 5e-4 / 5e-4 m/s | 3,9e-4..5,1e-4 |
| Wind N / E / D | 1,9e-3 / 4,8e-3 / 9,7e-4 m/s | stabil 1,5e-3..4,8e-3 |
| g_load, eff. Vertikalbeschl., Drehrate | 1,9e-5, 1,4e-5, 7e-6 | stabil |
| Druckhoehe | 2,9e-3 m | 2,7e-3..2,9e-3 (= 1 ULP `powf`) |
| Magnetfeld (nav_induction) | 1,9e-6 | 1,2e-7..1,9e-6 |

- Abweichung waechst **nicht** mit der Flugdauer (keine Drift, kein Aufschaukeln); die Filter sind kontraktiv. Der erste Block enthaelt einen Einschwing-Ausreisser: in den ersten ~5 s weicht `vario` bis 1,4 m/s ab (Flug 080609; 094159 bis 2,1 m/s), `vario_average` in den ersten ~30-40 s bis 0,2 m/s, danach nur noch 4e-4. Ursache vermutlich: Startwerte des Druck-Kalman/Differenzierers bei der ersten GNSS-/Pitot-Auswertung, in Host-C++ vs Rust aber gleich (Host bitgleich).
- 062618 hat bei 543-550 s einen kurzen Wind-Ausschlag bis 1,7e-2 m/s (76 Ausgaben).
- Bitweise sind 99,9 % der Vario-/Windwerte zwischen den Modellen ungleich (Rauschen am letzten Bit), Lage 3-50 %, die Betraege sind die obigen.

**Vergleich mit der protokollierten Firmware-Ausgabe (nur Groessenordnung)** - der Treiber kennt Konfiguration, Kalibrierung, Druck-Offset und `organizer`-Logik nicht (kein Organizer-Port): feste Deklination 3 Grad / Inklination 64 Grad, F9P-Typ, unkalibrierte Magnetometer.
IAS **bitgleich** zum Log; Kurs (yaw) Median 0,013 rad (0,7 Grad); Vario-Mittel 0,24 vs 0,241 m/s, Median |Diff| 0,08 m/s; Wind Median 0,29 m/s (Mittel -12,3/23,3 vs -12,4/23,0); g_load 0,02; Fluglage roll/pitch Median 0,07/0,015 rad (Magnetometer-Kalibrierung fehlt);
TAS Median 0,17 m/s (Dichte), Druckhoehe um 54-66 m (Druck-Offset der Konfiguration fehlt), `nav_induction` verschieden (Kalibrierung fehlt). Diese Zahlen bewerten die Kette Navigator, nicht Organizer-Details; sie zeigen aber, dass Rust/C++ auf echten Daten realistische Werte liefern.

## 14. Mutanten 29-47 (Einheit 5)
Jeder Mutant ist eine absichtliche Aenderung im Rust-Port; erkannt = der Pruefstand zeigt Abweichungen. Zahlen: abweichende Eintraege Host (`cmsis`, C++ ohne Fusion) / Geraet (treues O0-Orakel; dort sind es ohne Mutant 1 Grundabweichung durch `powf`, Abschnitt 12, die in den Geraete-Zahlen mitgezaehlt ist). Reihenfolge: `bash mut.sh` (Abschnitt "Einheit 5" und "Navigator").

| Nr | Aenderung | Host | Geraet | Ergebnis |
|---|---|---|---|---|
| 29 | `MAG_CALIBRATION_LETHARGY` 0,75 -> 0,74 (calculate) | 159 | 160 | erkannt |
| 30 | `arm_mat_mult`: Produkt nicht fusioniert (`a*b+sum`) | 0 | 647 | erkannt, **nur im Geraete-Orakel** (reiner FMA-Mutant) |
| 31 | Gitter-Klemme `lat > 34` statt `> 35` (earth_induction) | 0 | 1 (Grundabw.) | **gleichwertiger Mutant**: ergibt fuer jede Eingabe dasselbe Ergebnis (i=35 bleibt 35) |
| 32 | Rotationsschwelle 1e-4 -> 1e-3 (sensor_orientation) | 125 | 126 | erkannt |
| 33 | `wing_tilt_is_sufficient` 0,052 -> 0,053 | 2 | 3 | erkannt (nur 2 Faelle: Grenzwert) |
| 34 | `NEGLECTABLE_WIND` 0,001 -> 0,002 | 17 | 18 | erkannt (Wind 6, Navigator 11) |
| 35 | soaring_averager: Sektormittel ab 1 statt 2 Werte | 634 | 635 | erkannt |
| 36 | airborne_detector: `LEVEL` 200 -> 199 | 249 | 250 | erkannt |
| 37 | gyro_gain_adjust: `MIN_SAMPLES` 6000 -> 5999 | 21 | 22 | erkannt |
| 38 | Pt2-Tune: Koeffizienten-Pruefung weggelassen | 219 | 219 | erkannt |
| 39 | wind_observer: Reset des Relativwind-Beobachters nach Uebergang weggelassen | 214 | 215 | erkannt |
| 40 | Navigator `AIRBORNE_TRIGGER_SPEED` 15 -> 16 | 22 | 23 | erkannt |
| 41 | Navigator TAS-Sprung-Schwelle 1,0 -> 1,1 | 120 | 120 | erkannt |
| 42 | Navigator TAS-Rate-Filter 0,02 -> 0,03 | 224 | 224 | erkannt |
| 43 | Navigator `along`-Klemme +-5 -> +-6 | 41 | 41 | erkannt |
| 44 | Navigator Pitot-Plausibilitaet IAS < 10 -> < 11 | 28 | 29 | erkannt |
| 45 | Navigator IAS-Kriterium zaehlt doppelt | 113 | 114 | erkannt |
| 46 | Navigator speist Dichte-Messung auch bei `static_pressure_valid=false` | 0 | 1 (Grundabw.) | **NICHT erkannt**: die Messung braucht >= 100 Messpunkte ueber einen Hoehenbereich; die 4.000-Schritt-Eintraege (40 s) reichen nicht. Luecke im Pruefstand (die Dichte-Beobachtung selbst ist in `air_density` mit 1.500 Eintraegen geprueft, nur das Gating im Navigator nicht) |
| 47 | Navigator F9X-Genauigkeitspruefung entfernt | 162 | 162 | erkannt |

Bilanz 19 Mutanten: 17 erkannt (davon 1 nur im Geraete-Orakel), 1 gleichwertig (31), 1 nicht erkannt (46).

## 15. Grenzen Stufe 1 (aktueller Stand)
- **Nicht portiert**: `organizer` (470 + 252 Zeilen: `update_at_100_Hz/10_Hz`, `initialize_after_first_measurement`, `update_magnetic_induction_data`, `manage_acceleration_calibration`, Orientierungs-Feinabstimmung, `on_command`). Er haengt an `system_state`, EEPROM-Schreiben, CAN/Kommando-Schicht, `configuration()`; das ist die Verklebung mit Treibern und der naechste Posten fuer Stufe 2 (siehe 16). Die Wiedergabe in 13.2 ersetzt ihn durch einen minimalen Treiber.
- **Nicht exakt**: `powf` (Abschnitt 12). Alles andere im NAV-Pfad ist im treuen O0-Orakel bitgleich.
- **Keine Hardwarepruefung**: QEMU-Cortex-M4 ist kein Chip; die Firmware-Toolchain/Version/Flags der `.cproject` wurden nachgebaut (arm-none-eabi 14.3), nicht die exakte CubeIDE-Version. Dass NAV bei -O0 liegt, ist aus `.cproject` + ELF belegt, nicht aus dem Build-Log.
- Die Wiedergabe laeuft nur auf dem Host (Rust gegen C++ bitgleich) und im Rust-Fusionsmodell; ein Lauf der 958.410 Saetze im QEMU-Orakel wurde nicht gemacht (Datentransport ueber Semihosting; `powf` waere ohnehin ein bekannter Unterschied).
- `update_experimental`, `update_diff_GNSS`-Pfade, Kreisflug-Lernen: geprueft ueber Zufallseintraege (Abschnitt 8) und den Navigator-Test, nicht ueber die Wiedergabe-Fluege (sie haben Fix-Typ 3, also D-GNSS-Weg; Fix-Typ 1 nur 10 Saetze).
- Die Mutantenliste ist eine Stichprobe (47 absichtliche Fehler), kein Beweis der Vollstaendigkeit.

## 16. Stand Stufe 1 / naechste Schritte

**Stand**: portiert und bitgleich im treuen Modell: Generic_Algorithms (Vektor/Matrix/Quaternion, Filter, 13 weitere Module), CMSIS-Mathe, Persistent_Data/ASCII/NMEA, NAV: atmosphere, air_density, Kalman x4, variometer, AHRS, Kompass-Kalibrierer inkl. `calculate()`, earth_induction, sensor_orientation_setup, wind_observer, soaring_averager, airborne_detector, gyro_gain_adjust, navigator.
Pruefstand: Host (C++-Originaldateien, 0 Abweichungen), Geraete-Orakel O0/O3 im QEMU (16.680 NAV-Eintraege, 1 bekannte `powf`-Abweichung), 47 Mutanten, 3 Echtflug-Mitschnitte (2,66 h) bitgleich Rust gegen C++.

**Stufe 2 (Mischbetrieb im Renode-Simulator)**:
1. ERLEDIGT (17.1): `powf` exakt (Abschnitt 12) - Voraussetzung fuer "0 Abweichungen" im Geraete-Orakel.
2. `larus_algo` als `staticlib` fuer `thumbv7em-none-eabihf` (no_std, `panic=abort`) mit `extern "C"`-Huelle; erst Blattmodule (atmosphere/variometer), dann navigator. In der C++-Firmware einzeln gegen die Rust-Fassung austauschbar (CMake/CubeIDE-Schalter je Modul), Renode mit dem synthetischen Flug (`renode_sim/larus/fluege_sensor`) UND den `.f124`-Echtfluegen (Rohsensoren in den Simulator einspielen), Ausgabe-Protokoll Modul fuer Modul gegen die reine C++-Firmware vergleichen.
3. Flash-Budget messen: `staticlib` nach `-Os`/LTO verlinken, `arm-none-eabi-size` vor/nach (Stufe 0: Plattform +38 KB; hier kommt der NAV-Code dazu; noch nicht gemessen).
4. `organizer` portieren (hinter einem `Trait` fuer EEPROM/`system_state`/Kommandos), danach die Wiedergabe ueber den Organizer statt des Minimaltreibers - dann ist ein Vergleich gegen die Log-Ausgaben der echten Firmware (Abschnitt 13.2, letzter Absatz) belastbar (Konfiguration, Kalibrierung, Druck-Offset aus `configuration.lrsx`).
5. Hardware-Probe (ein echter Chip), SDIO/CAN/USB aus Stufe 0 getestet, bevor irgendetwas ausgeliefert wird.
Entscheidungen fuer Thomas/Klaus: keine offene Frage mehr zu FMA (NAV ist -O0, siehe 11.1); offen bleibt nur, ob Stufe 2 den Organizer vor oder nach dem ersten Mischbetrieb bekommt.

## 17. Stufe 2 (18.12.): Mischbetrieb - powf exakt, `larus_algo` als Staticlib, Flash-Budget, Renode
Alles auf dem Mac, nichts auf dem Pi, nichts gepostet/gepusht, `nice`, `cargo -j 2`, immer nur ein Renode-Lauf. Das Original-Repo `larus-fixes` blieb unveraendert; die Firmware wurde in einer Kopie
(`/Volumes/Arbeit/bau/larus/stufe2_kopie`, eigenes lokales Git, 2 Commits) veraendert, der Simulator in `/Volumes/Arbeit/bau/renode_sim/larus_s2` (Kopie von `renode_sim/larus`).
Skripte/Ergebnisse dieser Stufe: `rust_stufe0/stufe2/` (`mixbuild.sh`, `run_s2.sh`, `run_beide.sh`, `nmea_cmp*.py`, `firmware_huelle.patch`, `renode/` mit den NMEA-Mitschnitten).

### 17.1 `powf` exakt (Abschnitt 12 erledigt)
`algo/larus_algo/src/newlib_pow.rs`: `powf` der Newlib (`__ieee754_powf`, Sun-fdlibm `ef_pow.c`) mit den 31 fusionierten Stellen. Die Fusionsstellen stammen aus dem GCC-14.3-Zwischencode
(`-O2 -fdump-tree-optimized`, 31 `.FMA`-Aufrufe = die 31 `vfma/vfms` der Bibliothek); ein erster Rust-Entwurf lag damit sofort bei **0 Abweichungen auf den 880.000 Druckwerten** (vorher 346).
Zwei Befunde, die ein Test nur mit Druckwerten nie gefunden haette (Breitentest 2.000.000 Eingaben: Zufall, negative Basis mit ganzzahligem y, y bis 1e9, Subnormale, Sonderwerte, NaN/Inf; `device/driver_pow2.c` im QEMU gegen `newlib_pow::powf`, `harness/src/bin/pow2_check.rs`):
- Die Newlib der Toolchain ist **aelter** als der Quelltext im Netz (HEAD): Ueberlaufschwelle `FLT_UWORD_EXP_MAX = 0x43000000` (nicht 0x7f800000); 223.073 Abweichungen bis das stimmte.
- Die Newlib-`scalbnf` liefert fuer Ergebnisse mit `Exponentenfeld(x) + n <= -23` **0** statt der korrekt gerundeten kleinsten Subnormalen (200.000-Fall-Test im QEMU, 2.477 Abweichungen gegen `libm::scalbnf`, Regel danach 0 Abweichungen). Nur fuer Ergebnisse im Subnormalbereich relevant, nicht fuer Druckhoehen.
Ergebnis: **powf: 2.880.000 Eingaben, 0 Abweichungen** (880.000 + 2.000.000). Geraete-Orakel NAV (treues O0-Modell, `cmsis,fma,o0`): **16.680 Eintraege, 0 Abweichungen**, Navigator 300/0 (vorher 1 Abweichung durch powf). `fmath::pow` nutzt im Geraetemodell (`fma`) jetzt `newlib_pow::powf`.
Grenze: geprueft nur fuer die Toolchain Arm GNU 14.3.Rel1 (Newlib-Stand dieser Toolchain). Fuer `powf(x, y)` mit Subnormal-Ergebnis stimmt die Newlib-Regel nur im getesteten Bereich (x in [0,5; 2), n in [-170; -91]).

### 17.2 `larus_algo` als Staticlib `thumbv7em-none-eabihf`
Neues Crate `algo/larus_fw` (`crate-type = staticlib`, `no_std`, kein `alloc`, `panic = abort` im Profil `fw`: opt-level s, LTO fat, codegen-units 1). `larus_algo` bekam dafuer Features:
`alloc` (Standard an; ascii/nmea/persistent brauchen es, die Staticlib laeuft ohne), `hwfma` (Hardware-`vfma.f32` und `vsqrt.f32` per Inline-Assembler statt `libm::fmaf`/`libm::sqrtf` in Software), `c-math` (`arm_sin_f32`/`arm_cos_f32` aus der C-Firmware aufrufen statt die 2-KB-Tabelle doppelt zu fuehren), `fw` = `cmsis,fma,o0,hwfma`.
Compiler-Flags fuer den Chip: `algo/.cargo/config.toml` (`-C target-cpu=cortex-m4 -C target-feature=+vfp4,-fp64,-d32`; ohne diese Zeilen kennt der Inline-Assembler keine VFP-Register; `-fp64` damit nie ein Doppel-Befehl entsteht, der auf dem M4F einen Fault loest - geprueft: 0 `.f64`-Befehle im Archiv).
`extern "C"`-Huelle (`larus_fw/src/lib.rs`, C-Header `larus_fw/larus_rs.h`): **atmosphere** (15 Funktionen) und **variometer** (13 Funktionen) als Blattmodule; Zustand liegt im C++-Objekt (`alignas(8) uint8_t buf[256]` bzw. `[184]`, Groessen per `const _`-Pruefung abgesichert), Rust belegt keinen Speicher. `navigator` (7 Funktionen) hinter dem Feature `navigator` nur als Groessenmessung.
Zwei Fallen beim Verlinken (beide behoben, `larus_fw/build_fw.sh`):
1. Die Rust-Staticlib bringt `compiler_builtins` mit eigenen `sinf`/`cosf`/`powf`/`memcpy` mit. Im C++-Link haetten sie die Newlib-Funktionen des C++-Codes **ueberschrieben** (anderes Verhalten ausserhalb des Rust-Codes, Flash +17,6 KB). Loesung: `compiler_builtins`-Objekte aus dem Archiv entfernen, mit `ld -r` zu einer Datei binden, mit `objcopy --keep-global-symbols` nur die `larus_*`-Symbole exportieren; Soft-Double und `memcpy` liefert dann die libgcc/Newlib der Firmware.
2. Das Panik-Geruest (`core::fmt` fuer Indexfehler, ca. 2,4 KB) kam in der ersten Fassung ueber die Sinus-Tabelle mit; mit `c-math` ist es weg. Mit `-Zbuild-std`/`panic_immediate_abort` (nur Nightly) liesse sich das Geruest bei einem Navigator-Port komplett vermeiden; nicht verwendet.
Firmwarekopie: `atmosphere.h` und `variometer.h` haben unter `LARUS_RS_ATMOSPHERE` / `LARUS_RS_VARIOMETER` eine Huellenklasse mit identischer Schnittstelle (inkl. `signal_logger_event(AIR_DENSITY_MODIFIED | code)` auf C++-Seite), `variometer.cpp`/`atmosphere.cpp` werden dann uebersprungen; `ci_build.py` liest `LARUS_RS_FLAGS`/`LARUS_RS_LIB`. Je Modul einzeln schaltbar. Patch: `stufe2/firmware_huelle.patch`.

### 17.3 Flash-/RAM-Budget (Arm GNU 14.3, `ci_build.py` Release, .cproject-Flags; NAV-Ordner -O0 wie in Abschnitt 11.1)
| Firmware | FLASH (Linker) | text+data (`arm-none-eabi-size`) | RAM .data+.bss | CCMRAM |
|---|---|---|---|---|
| reine C++ (Kopie, unveraendert) | 366.356 B (93,17 %) | 293.156 + 73.200 | 73.200 + 111.440 | 64 KB (100 %) |
| gemischt: atmosphere + variometer in Rust (`fw`: -Os, LTO) | **367.212 B (93,39 %)** | 294.008 + 73.200 | unveraendert | unveraendert |
| Unterschied | **+856 B (+0,23 %)** | +852 B | 0 | 0 |
(Die 368.444 B aus Abschnitt 1 waren eine andere Messung - Gesamtbild der Release-Firmware; hier ist die Vergleichsbasis derselbe Build ohne und mit Rust.) Zwischenstaende beim Verbessern: +17.616 B (naive Staticlib, compiler_builtins-Ueberschreibung) -> +8.956 B (isoliert) -> +856 B (`c-math`, `vsqrt`).
Die Rust-Seite der beiden Module: 8.002 B im Endlink (`AirDensityObserver::feed_metering` 1.672, `powf` 1.512, `Variometer::update_at_100hz` 1.092, `Pt2::tune` 764 ...); die C++-Seite wurde um etwa 8,1 KB kleiner (-O0-Code der beiden Module und der Filter-Instanzen).
**Ganzer NAV-Pfad in Rust** (Navigator mit AHRS, Wind, Variometer, Atmosphaere, Airborne; ohne `organizer`, `earth_induction_model`, Kalibrierer-Hilfen): von den Exporten erreichbarer Rust-Code **25.548 B** (`-Os`) bzw. **22.092 B** (`opt-level z`), gegen **25.799 B** der entsprechenden C++-Objekte (AHRS, navigator, air_density_observer, variometer, Kalman; Abschnitte `.text/.rodata` der Linker-Karte). In Rust stecken davon ca. 2,4 KB Panik-/Format-Geruest und eigene `atan2`/`asin` (1,1 KB; im Mischbetrieb ueber `c-math` aus der C-Firmware ersetzbar). Der Navigator wurde NICHT in die C++-Firmware eingehaengt (haengt an `organizer`/Treibern), das ist eine Groessenmessung, kein Lauf.
Folgerung: Rust (-Os) ist gegenueber dem -O0-C++ der NAV-Module **flash-neutral**; zusammen mit Stufe 0 (Plattform 38 KB gegen ca. 140-170 KB C-Plattform) bleibt die Gesamtaussage "passt in 384 KB" bestehen. RAM: je 256 + 184 B Zustand statt der C++-Member; auf Linker-Ebene unveraendert (CCMRAM ist schon voll). Rechenzeit (Zyklen) ist NICHT gemessen (Renode hat keinen Zyklenzaehler, DWT fehlt).

### 17.4 Renode: gemischte Firmware mit dem synthetischen Flug
Aufbau: `larus_s2` (Kopie), je Firmware ein Lauf (nacheinander), synthetischer Flug `fluege_sensor/synthetisch_sensoren.csv`, **157 s virtuelle Zeit** (Stand, Startlauf ab 20 s, Schlepp bis ca. 150 s; kein Ausklinken, keine Thermik: wegen der Last auf dem Mac, bis 40 min je Lauf; Renode-Lauf 150 s-Option). Zusaetzlich zeichnet `gesamt.resc` die NMEA-Ausgabe auf USART1/USART2 mit (`UART_DIR`; USART1 und USART2 sind byteweise gleich). Die SD-Protokolle (`.lrsx`) enthalten Rohsensoren, keine Navigator-Ausgabe; verglichen wurde deshalb die NMEA-Ausgabe.
| Lauf | Ergebnis |
|---|---|
| C++ (`S2_cpp`) | 157,0 s, Ticks 157.002, Reset_Handler 1, kein HardFault/BusFault/UsageFault/MemManage/Error_Handler, 2.390 NMEA-Saetze, 69.189 B, SD 66 Lese-/1.919 Schreibbloecke |
| C++ nochmal (`S2_cpp2`) | **identisch**: 0 abweichende Saetze, `.lrsx` byteweise gleich -> Renode ist deterministisch |
| gemischt (`S2_mixed`) | 157,0 s, Ticks 157.002, Reset_Handler 1, **keine Fehler**, 2.390 NMEA-Saetze (gleiche Zahl je Typ: PLARA 599, PLARV 599, PLARW 697, GPRMC/GPGGA/PLARB/PLARD/PLARF je 99), 69.783 B (= +6 B x 99 PLARF, Versionskennung `8901ae9-dirty`), SD-Bloecke 66/1.919/3.143 Kommandos **identisch** |
Inhalt der NMEA-Saetze (ohne PLARF; 2.291 Saetze): **2.150 identisch, 141 (6,2 %) weichen ab**, nie im Format, nur in Zahlen: `PLARV` Vario 55 mal um 0,01-0,02 m/s, Mittel 28 mal um 0,01, Hoehe/TAS je 2 bzw. 5 mal um 1 (Rundung), `PLARA` (Lage, **unveraenderter C++-AHRS**) 25 mal um 0,1 Grad, `PLARW` 12 mal um 1, GPS-Position 8 mal um 0,0024 Bogenminuten (ca. 4 m), `PLARD` 7 mal 0,04.
**Einordnung (ehrlich):** Die erste Abweichung liegt bei Flugzeit 20 s (Beginn der Bewegung) und betrifft zuerst die Lage `PLARA` (unveraenderter C++-Code), erst 10 Saetze spaeter das Vario. Auch die Rohdaten im SD-Protokoll weichen ab (176.854 von 901.120 B im Flugprotokoll). Das ist die Signatur eines **verschobenen Abtastzeitpunkts** der Sensor-/GNSS-Eingaben im Simulator (anderer Befehlszaehler pro Aufruf -> Aufgabenablauf verschiebt sich um Mikrosekunden), nicht eines anderen Algorithmus. Ein Beweis der Bitgleichheit im Gesamtsystem ist das NICHT; die Bitgleichheit der Module ist durch den QEMU-/Host-Pruefstand belegt (17.1, Abschnitt 11), der Renode-Lauf belegt: **die gemischte Firmware laeuft, bootet, flog 157 s ohne Fehler, gleiche Ausgabestruktur und -menge, Zahlen innerhalb der letzten angezeigten Stelle.**

### 17.5 Grenzen Stufe 2
- Renode-Flug nur 157 s ohne Thermik/Ausklinken/Landung, nur GNSS-Typ M9N, synthetische Sensorwerte; die `.f124`-Echtfluege wurden NICHT eingespielt (das braucht einen Sensor-Konverter fuer Rohdaten ausserhalb des synthetischen Formats).
- Nur die Blattmodule atmosphere und variometer sind gemischt gelaufen; der Navigator-Austausch ist nicht gebaut (Organizer/Treiber-Kopplung), nur sein Flash gemessen.
- Kein Zyklen-/Stack-Vergleich, keine Hardwarepruefung (kein Chip). Das FPU-Verhalten (`vfma`, `vsqrt`, Soft-Double aus libgcc) laeuft in Renode/QEMU, ist aber kein Siliziumbeleg.
- Mathe-Pruefung der Kopie nur mit Arm GNU 14.3.Rel1; die Firmware-Release wird mit der CubeIDE-Toolchain gebaut (nicht bitgleich zu `ci_build.py`).
- Stufe 2 Rest: Organizer-Port (Plan Abschnitt 16, Punkt 4), Echtflug-Einspeisung in Renode, Navigator als Ganzes tauschen, Hardware-Probe.

## 18. Stufe 2b (18./19.12.): Navigator in der gemischten Firmware, Organizer, ESP32

Alles auf dem Mac, nichts gepostet, nichts auf dem Pi. Die Zahlen stammen aus den genannten Laeufen.

### 18.1 Korrektur ROADMAP_RUST.md
FMA-Aussage korrigiert (FMA nur in CMSIS, arm_mat, Mikrofon, NMEA, Newlib-powf; NAV-Code der echten Firmware ist -O0 ohne FMA) und Stand Stufe 0-2 nachgetragen (Datei ausserhalb dieses Git: `larus-fixes/ROADMAP_RUST.md`). Abschnitte 12/16: "offen ef_pow" als erledigt markiert (Commit "powf-Vermerk erledigt").

### 18.2 Organizer in Rust (`nav_organizer.rs`) mit Pruefstand
Portiert: Logik von `organizer.cpp` (Initialisierung, 100-Hz/10-Hz-Zyklus, Kommandos, Beschleunigungs-Kalibrierung mit 6 Lagen, Sensorlage/Feinabgleich, Landung inkl. Kalibrierwerte speichern). EEPROM, CAN und `system_state` laufen ueber das Trait `Host`, also ohne Hardware testbar. Dazu `Navigator::set_config`, `Ahrs::calibration_to_store`, `pending_event`.
Pruefstand `harness/src/bin/org_check.rs` gegen die unveraenderte `organizer.cpp` (Referenz `cpp/org_ref.cpp`, bitgenau):
- 120 Seeds x 8000 Schritte: 2.412.073 Operationen, 617.490.688 Felder, 0 Abweichungen. Abgedeckt: alle 10 Kommandos je 493-1035 mal, 48 abgeschlossene Beschleunigungs-Kalibrierungen, 837 EEPROM-Schreibvorgaenge, 23 Landungen, 59 SYSTEM_ERROR.
- 6 Seeds x 100.000 Schritte: 1.513.217 Operationen, 387.383.552 Felder, 0 Abweichungen.
- Haupt-Harness nach der build.rs-Aenderung (`-fno-strict-aliasing`, noetig weil `retrieve_data` unter -O2 sonst weg-optimiert wurde): "GESAMT abweichende Faelle: 0".
- Mutanten: M2, M3, M4 (nur im Langlauf), M5, M6, M8 erkannt. **Ueberlebt: M1 (MINIMAL_ACC 0,41, Rauschen im Test zu klein), M7 (fine_tuning_applied), M9 (cleanup schreibt keine Kalibrierung; ohne `calculate()` entsteht kein "Kalibrierung fertig"-Ereignis).** Die Pruefung ist dort also nicht beweisend.
Grenzen: `calculate()` des Kompass-Kalibrierers und `trigger_compass_calibrator_3D_calculation` nicht portiert; EEPROM-Rueckschreibpfad nur teilweise geprueft; Konfigwerte werden einmal im Konstruktor gelesen; keine Hardware.

### 18.3 Navigator in der gemischten Firmware
Wrapper `navigator_t` (`-DLARUS_RS_NAVIGATOR`, gleiche Schnittstelle, 55 exportierte `larus_*`-Symbole, `larus_rs.o` 34.651 B text). Aenderungen in der Kopie `stufe2_kopie` als `stufe2/navigator_huelle.patch`.
Flash (Arm GNU 14.3): reine C++ 366.356 B; mit Navigator 369.332 B (93,9 %) = **+2.976 B (+0,8 %)**; .bss 119.632 B, RAM 97,5 %, CCMRAM 100 % (unveraendert).
**Befund: die Firmware laeuft damit auf dem echten Chip NICHT.** Zwei Ursachen, beide gefunden:
1. Der Rust-Zustand ist 9152 B (davon rund 5,4 kB zwei eigene `CompassCalibrator3D`, die in der C++-Firmware als Globale in der mag_calc-Region liegen). `organizer_t` ist eine lokale Variable des communicator-Tasks (Stack 8 KB, MPU). Zudem baut `larus_navigator_init` das Objekt als Temporaer auf dem Stack (2x 9152 B): bei Rust-Init sind rund 18-26 KB Stack noetig. Ein `#[inline(always)]`-Versuch machte es schlechter (16 KB Frame) und wurde zurueckgenommen.
2. Statische Variable (`.bss`) ist fuer Tasks per MPU gesperrt (nur common_data, Stack, mag_calc, EEPROM). Eine `static float c[9]` und ein statischer Zustandspuffer loesten MemManage (CFSR 0x82) aus. `cfg()` ist dafuer auf einen lokalen Puffer umgestellt. Der common_data-Block hat nur ca. 5,2 kB frei, der Zustand passt nicht hinein.
Produktionsloesung (nicht gemacht, Entwurf noetig): Rust-`Ahrs` soll die C++-Kalibrierer per Zeiger verwenden statt eigene zu halten (Zustand ca. 3,8 kB, passt in common_data bzw. Stack) und `Navigator` direkt am Zielort initialisieren (MaybeUninit, feldweise).
Simulator-Variante `-DLARUS_RS_SIMBIG` (nur zum Testen der Logik): RAM im Linkerlauf 192 KB, Task-Stack 32 KB, Zustand im Objekt. Passt NICHT auf den echten Chip (Flash 370.500 B).

### 18.4 Renode-Vergleich (150 s, je ein Lauf, nacheinander)
Alle Laeufe ohne Fehlerzaehler, 2291 NMEA-Saetze (ohne PLARF), 157,0 s virtuelle Zeit. Referenz C++ ist deterministisch (S2_cpp gegen S2_cpp2: 0 Abweichungen).
| Vergleich | abweichende Saetze |
|---|---|
| synthetisch: C++ gegen Navigator-Mix | 383 von 2291 (16,7 %) |
| synthetisch: Atmosphaere+Vario-Mix gegen Navigator-Mix | 308 (13,4 %) |
| echt (Welle, 150 s ab 3860 s, Flug 260613_080609): C++ gegen Navigator-Mix | 1745 (76,2 %) |
| echt: C++ gegen Atmosphaere+Vario-Mix | 1162 (50,7 %) |
| echt: Atmosphaere+Vario-Mix gegen Navigator-Mix | 1602 (69,9 %) |
Einordnung (ehrlich): Der Atmosphaere+Vario-Mix ist im Host-Test bitgenau, und trotzdem weicht er auf dem echten Flug in 50,7 % der Saetze ab. Die Hauptursache ist also die Zeitverschiebung im Simulator (Rust-Code braucht andere Instruktionszahl, der Simulator zaehlt virtuelle Zeit, Abtastzeitpunkte rutschen um einen Takt; sichtbar an GPGGA-Zeitfeld 1 s) und nicht die Navigator-Logik. Im Kreisflug des echten Flugs wirkt jeder Takt Verschiebung stark (Lage-Feld 3 bis 3,5 Grad, Wind-Richtung bis 359 = Umlauf 0/360, Variometer bis 4 m/s). Der Navigator-Anteil ist damit nicht sauber abtrennbar. Nicht gemacht: Vergleich mit identischem -O0 beider Firmwares und zeitneutrale Einspeisung (waere der naechste Schritt). Das Bitgleich-Argument fuer den Navigator bleibt der Host-Pruefstand (Abschnitt 13/14). Hinweis: Echtflug ist D-GNSS (Fix 3), der Simulator laeuft im M9N-Modus (Kurs aus Magnetometer).
Hilfen: `stufe2/real_zu_sim.py`, `stufe2/run_real.sh`, `stufe2/alle2.sh`.

### 18.5 ESP32 in Rust (Groessenmessung)
Klassischer ESP32 (Xtensa), esp-idf-svc 0.52, ESP-IDF v5.4.2, Toolchain nur unter `/Volumes/Arbeit/bau/larus/rust_esp` (4,1 GB Werkzeuge + 2,4 GB home). Minimalimage: WLAN (AP+STA), HTTP-Server mit "/" und "/status", Bluetooth-Classic SPP, opt-level s, LTO fat. Ergebnis (`esptool elf2image`): **App 1.524.656 B** gegen Arduino-Basis `wlan_link.ino.bin` 1.886.096 B (-361.440 B, -19 %). ELF: text 1.273.719, data 262.512, bss 45.361. Grenzen: nur Groesse, nie auf Hardware gestartet, kein Larus-Protokoll darin, Einstellungen (Bluedroid, Partition) nicht mit der Arduino-Konfiguration abgeglichen. Dateien: `esp_min/`.

### 18.6 Offen
Navigator ohne doppelte Kalibrierer und mit In-Place-Init (Abschnitt 18.3), danach Lauf mit echten Stack-/RAM-Grenzen; Vergleich mit identischem -O0; zeitneutrale Simulator-Einspeisung; `calculate()` des Kalibrierers portieren und Mutanten M1/M7/M9 toeten.

## 19. Stufe 2c (19.12.): Navigator auf dem ECHTEN Chip-Layout, Organizer-Mutanten, Zeiteffekt im Renode

Alles auf dem Mac, nichts gepostet, nichts auf dem Pi, nice, `cargo -j 2`, immer nur ein Renode-Lauf.

### 19.1 Navigator ohne doppelte Kalibrierer, mit In-Place-Initialisierung (Entwurf 18.3 umgesetzt)
- `Ahrs` haelt die zwei `CompassCalibrator3D` bei Feature `extcal` nur noch als Zeiger (`CalField`, Deref auf das externe Objekt). Ohne das Feature bleibt alles wie vorher (Host-Pruefstand unveraendert).
- Die Kalibrierer sind jetzt die C++-Globals `compass_calibrator_3D` / `external_compass_calibrator_3D` in der mag_calc-Region (MPU-konform, gemeinsam mit dem Rechen-Task). Die C++-Klasse `compass_calibrator_3D_t` ist unter `LARUS_RS_NAVIGATOR` eine duenne Huelle (alle Aufrufe gehen an Rust: init, learn, calibrate, set/get_current_parameters, is_plausible, rotate_parameters, calculate). `calculate_with(&mut MagCalcData)` rechnet in den Puffern des Aufrufers (Layout wie `magnetic_calculation_data_t`, 1408 B); Rechen-Task-Stack 256 -> 512 Worte (Frame der Rust-Funktionen zu gross fuer 1 KB). `calculate()` fuer den Host ruft dieselbe Funktion (Einheit 5: bitgenau gegen C++, unveraendert 0 Abweichungen).
- Zusatzfund: In der Mischfirmware wurde die Rechenanforderung (`trigger_compass_calibrator_3D_calculation`) nie ausgeloest, weil Rust nur einen Zaehler hochzaehlte. Jetzt gibt der Wrapper die Anforderungen nach jedem 100-Hz-Schritt an die C++-Funktion weiter (`larus_navigator_take_calc_requests`).
- `Navigator::init_at` schreibt jedes Feld direkt an den Zielort. Stack-Frame von `larus_navigator_init` vorher 9192 B, jetzt 40 B (`init_at` 1168 B, groesster Frame der ganzen Bibliothek). Navigator-Zustand 9152 -> 3808 B; er liegt wie das C++-Original im `organizer_t` auf dem **8-KB-Task-Stack** (unveraendert 2048 Worte).
- Speicher (Release, Arm GNU 14.3, echtes Layout): FLASH 370.552 B gegen 366.356 B reine C++ = **+4.196 B (+1,1 %)**, .bss 111.440 B (unveraendert), RAM 91,3 %, CCMRAM 100 % (unveraendert). `larus_rs.o`: 38.173 B text.
- **Renode mit dem echten Layout (kein SIMBIG, kein vergroesserter RAM): kein MemManage, kein Reset, 157,0 s virtuelle Zeit, 2291 NMEA-Saetze.** Die Rust-Seite ist nur im Simulator gelaufen, nicht auf Hardware. Der Rechenpfad `calculate` in der Firmware wurde im 150-s-Lauf nicht ausgeloest (kein abgeschlossener Kreisflug); er ist nur ueber den Host-Pruefstand (bitgenau) abgedeckt.

### 19.2 Organizer-Pruefstand verschaerft, Mutanten M1/M7/M9 getoetet
Aenderungen am Pruefstand: Kalibrierposen mit Nebenachsen knapp ueber/unter der Schwelle (0,405), Schnappschuss um den externen Kompass (gespeicherte Matrix, Parameter, Status) erweitert, neue Operation "Kalibrierung aktualisiert" (setzt die Flags und neue Parameter auf beiden Seiten, wie nach `calculate()`), Abdeckungszaehler fuer die Feinabgleich-Drehung. Neue Mutanten als Features `mutant_o1` (MINIMAL_ACC 0,41), `mutant_o7` (fine_tuning_applied wird nicht weitergegeben), `mutant_o9` (cleanup_after_landing schreibt nichts).
- Original: 120 Seeds x 8000 Schritte: 2.424.357 Operationen, 620.635.392 Felder, 0 Abweichungen; 6 Seeds x 100.000 Schritte: 1.522.611 Operationen, 389.788.416 Felder, 0 Abweichungen; Haupt-Harness (`host.sh`) GESAMT abweichende Faelle 0.
- Mutanten (120 x 8000): **M1 erkannt** (234.662 Operationen weichen ab), **M9 erkannt** (172.497), **M7 erkannt** (1.191.044; vorher unsichtbar, weil der externe Kompass nicht im Schnappschuss stand; Feinabgleich-Drehung mit externem Kalibrierer 181 mal erreicht, im Mutant 0 mal).
- Grenzen: Die Kalibrierung wird im Test durch Setzen der Parameter/Flags nachgestellt, nicht durch einen echten Kreisflug (ein vollstaendiger Kreisflug mit konsistentem Magnetfeldmodell fehlt). EEPROM-Rueckschreibpfad ueber den Host-Stub.

### 19.3 Zeiteffekt im Renode getrennt vom Navigator
Setup: beide Firmwares mit `-O0` fuer die C++-Teile (`Release-cppO0` 400.000 B, `Release-navO0` 403.008 B; passen nur mit vergroessertem Flash-Bereich im Linkerskript, nur fuer den Simulator, Skript danach zurueckgesetzt). Rust bleibt `opt-level s`: Rust-`-O0` ist nicht vergleichbar zu C++-`-O0`, ein identischer Befehlstakt ist damit nicht herstellbar.
Die Sensorwerte folgen der virtuellen Zeit, die Ausgabe-Saetze werden asynchron abgetastet; Befehlszahl-Unterschiede verschieben dadurch die Abtastzeitpunkte. Negativkontrolle ohne Rust: dieselbe reine C++-O0-Firmware mit um 1/2/4/10/20 ms verschobener Sensor-Zeitachse (echter Wellenflug, 150 s, 2291 Saetze, ausgerichtet mit `nmea_cmp3.py`):
| Vergleich (echter Flug, M9N-Modus) | abweichende Saetze |
|---|---|
| C++ -O0 gegen C++ -O0, Sensorzeit +1 ms | 7,2 % |
| +2 ms | 9,0 % |
| +4 ms | 13,8 % |
| +10 ms | 32,7 % |
| +20 ms | 44,2 % |
| C++ -O0 gegen Navigator-Mix -O0 | **29,5 %** |
| C++ Standard gegen C++ -O0 (gleicher Quelltext) | 88,1 % |
Synthetischer Flug: C++ -O0 gegen +4 ms 2,2 %, gegen Navigator-Mix 6,5 %. Wiederholbarkeit: zwei Laeufe mit +4 ms identisch (0 Abweichungen).
Bewertung (ehrlich): Die Abweichung des Navigator-Mixes (29,5 % bzw. 6,5 %) liegt im Bereich einer reinen Zeitverschiebung von rund 9 ms (bzw. unter 4 ms) und unter dem Unterschied zwischen zwei reinen C++-Uebersetzungen (88 %). Es gibt also keinen Hinweis auf eine Algorithmusabweichung, aber auch keinen Beweis daraus: ein Zahlenvergleich der NMEA-Saetze trennt Navigator und Zeit nicht. Der Nachweis der Bitgleichheit bleibt der Host-Pruefstand (Abschnitte 13, 14, 19.2). Eine zeitneutrale Einspeisung (Takt statt virtueller Zeit, oder Zustandsvergleich je 100-Hz-Zyklus per Hook) ist nicht gebaut.
**D-GNSS-Modus: nicht erreicht.** Mit `GNSS_CONFIG = 2` (SD-Konfig, F9P_F9P) und F9P-Einspeisung laeuft die Firmware ohne Fehler, meldet aber Fix-Qualitaet 0 und Geschwindigkeit 0 (RMC "V"): die F9P-Rahmen werden in der Firmware nicht angenommen (die README der Einspeisung nennt den Modus ausdruecklich "nicht in der Firmware getestet"). Daher der Echtflug im M9N-Modus (Kurs aus dem Magnetometer), wie zuvor.

### 19.4 Dateien
`stufe2/navigator_huelle.patch` (C++-Wrapper, Proxy, Rechen-Task), `stufe2/run_gen.sh`, `alle5.sh`, `alle6.sh`, `nmea_cmp3.py`, Rust: `nav_ahrs.rs` (CalField, MagCalcData, `calculate_with`, `init_in_place`), `nav_navigator.rs` (`init_at`), `larus_fw` (Kalibrierer-Exporte, 68 Symbole).

### 19.5 Offen
Zustandsvergleich je 100-Hz-Zyklus (Hook im Simulator) statt NMEA; echter Kreisflug fuer den Kalibrierungspfad (calculate in der Firmware, Rechen-Task-Stack 512 Worte unter Last gemessen); F9P-Einspeisung in der Firmware zum Laufen bringen; Lauf auf Hardware.

## 20. Zustandsvergleich je 100-Hz-Zyklus, Kreisflug, Stack, D-GNSS (Stufe 2d)

### 20.1 Methode (Replay per Renode-Hook)
- Firmware-Huelle `stufe2/replay_shim.patch`: zwei leere `noinline`-Funktionen `larus_replay_init()` / `larus_replay_cycle()` (nur mit `-DLARUS_REPLAY`), aufgerufen vor `initialize_after_first_measurement` und direkt nach `notify_take` am Schleifenanfang des Communicators.
- `replay.py` (Renode-Python): Modus `rec` zeichnet je Zyklus Messdaten (obs 0x34 B), Koordinaten (0x48 B), externes Magnetometer, GNSS-Flag und den `system_state`-Parameter von `update_at_100_Hz` (Register r2) auf, dazu den Zustandsvektor (34 Floats) des Vorzyklus. Modus `play` schreibt dieselben Eingaben zyklusgenau (nicht zeitgesteuert) in die andere Firmware. Damit faellt der Zeiteffekt (asynchrone NMEA-Tasks) weg; nur der Algorithmus unterscheidet sich.
- Aufzeichnung immer mit reinem C++ (`cppR.elf`), Wiedergabe in der Rust-Mischfirmware (`navR.elf`). `svcmp.py` vergleicht Eingaben und jedes Feld bitweise. Kontrolle: C++ gegen C++ (Wiedergabe) = 0 Abweichungen.

### 20.2 Ergebnis (M9N-Modus)
| Lauf | Zyklen | Eingaben gleich | Zyklen mit Abweichung | Felder bitgleich |
|---|---|---|---|---|
| Echter Wellenflug, 150 s | 14 956 | ja (14 956/14 956, system_state-Arg ebenso) | 0 | 34 von 34 |
| Kontrolle C++ gegen C++ (Wellenflug) | 14 958 | ja | 0 | 34 von 34 |
| Synthetischer Thermikflug, 270 s (Kreisen 299-499 s) | 26 996 | ja | 0 | 34 von 34 |
Ausgaben sind nicht trivial (TAS 0-33,5; Vario -2,2..8,9; Wind n -65,8..32,9; flight_mode 0..3; 14 653 verschiedene TAS-Werte). Grenze: `nav_acc_gnss` ist in beiden Firmwares konstant 0 (C++ `report_data` fuellt es nicht), der Vergleich dort ist trivial. Fazit: Der Rust-Navigator ist im M9N-Modus bitgleich zum C++ je Zyklus. Die frueheren NMEA-Abweichungen (29,5 %) sind damit ein reiner Zeiteffekt der asynchronen Ausgabe-Tasks.

### 20.3 Kreisflug, Kalibrierungspfad, Stack
- Im synthetischen Thermikflug wird `trigger_compass_calibrator_3D_calculation` ausgeloest, `compass_calibrator_3D_t::calculate` laeuft 1x (Rust: `larus_cal_calculate` 1x), in C++ und Rust, ohne MemManage/HardFault/Reset. Echte Fluege enthalten keine Kreisabschnitte (Wellenfluege), daher synthetisch.
- Ergebnis der Berechnung: Logger-Ereignis 1 (ohne 0x100), d. h. `calculate()` hat die Kalibrierung ABGELEHNT, in C++ ebenso wie in Rust (gleiches Verhalten, aber der Annahme-Zweig mit Parameter-Speichern ist nicht geprueft). Ursache wahrscheinlich: synthetische Magnetometerdaten erfuellen die Plausibilitaetskriterien nicht; nicht weiter untersucht.
- Stack-High-Water-Mark (Fuellmuster 0xA5): MAG_CALC (identifiziert ueber die Groesse 1024 B -> 2048 B): C++ 344 B belegt, Rust 516 B von 2048 B (1532 B frei; passte auch in 1024 B). Communicator-Task (8192 B): C++ 5688 B, Rust 7184 B belegt, nur 1008 B frei (rund 1,5 KB mehr als C++, enthaelt den 1168-B-Rahmen von `init_at`). Das ist knapp und sollte bei weiteren Portierungen beobachtet werden. Weitere Stacks: 584 B/1024, 200 B/512, uSD 5880 B/8192.

### 20.4 F9P/D-GNSS
- Ursache der bisherigen Fehlfunktion gefunden: Der Communicator liest `GNSS_CONFIG` ganz am Start (vor der SD-Karte); die `ini` auf dem Image wird erst spaeter vom uSD-Task eingelesen und wirkt erst nach einem Neustart. Die Firmware lief deshalb im M9N-Modus mit 100-B-DMA-Puffer, der 172-B-Rahmen (PVT+RELPOSNED) wurde zerstueckelt (597 Fehler `GNSS_ERROR_1` in 60 s, Puffer um 42..72 B rotiert).
- Fix im Simulator: `probe_cal.py: gnss_rom_patch` setzt den Standardwert in der Konfigurationstabelle im Flash (`GNSS_ROM=2`). Danach: keine Fehler, GGA Qualitaet 1, RMC `A`, Geschwindigkeit 74,2 kn.
- Zustandsvergleich im F9P-Modus (60 s, 5932 Zyklen): Eingaben gleich (5932/5932). Kontrolle C++ gegen C++ 0 Abweichungen. ABER Rust gegen C++: Ausgabe weicht in 5922 von 5932 Zyklen ab. Bitgleich: IAS, TAS, Bodengeschwindigkeit, Kurs, slip_angle, pitch_angle, G_load, Druckhoehe, Luftdichte, nav_acc_gnss. Abweichend ab Zyklus 10 (erstes GNSS-Update): Lage (q0..q3, roll, pitch, yaw, max. 0,03-0,15), Wind (bis 15 m/s), Vario (ab Zyklus 1009, 0,26), turn_rate, nav_induction, magnetic_disturbance, flight_mode (82 Zyklen). Das ist ein ECHTER Befund: der D-GNSS-Zweig des Rust-AHRS (update_diff_GNSS bzw. Konfig/Heading-Pfad) ist in der Firmware nicht bitgleich zu C++ (der Quelltext von `update_diff_GNSS` sieht gleich aus; Ursache nicht lokalisiert). Der M9N-Modus ist davon nicht betroffen. Das ist das wichtigste offene Thema fuer die naechste Stufe.

### 20.5 Grenzen
Wiedergabe je Zyklus-Index; zeitgesteuerte Tasks (MAG_CALC) bleiben asynchron (hier identisch). Speicher-Wettlaeufe zwischen Schleifenanfang und Druck-/MTi-Tasks moeglich, nicht beobachtet. Verglichen wird nur der Zustandsvektor, nicht Kalibrierparameter oder NMEA. Nur Kreisflug synthetisch; F9P nur mit Wellenflug. X20D und F9P_F9H nicht geprueft.

### 20.6 Dateien
`stufe2/replay_shim.patch`, `replay.py`, `probe_cal.py`, `svcmp.py`, `run_rp.sh`, `gesamt_rp.resc`, `lauf_rp.sh`, `alle8..alle13.sh`, `gnss_feed.py` (Debugausgabe). Quelle der Simulatorlaeufe: `/Volumes/Arbeit/bau/renode_sim/larus_s2/laeufe`.

## 21. D-GNSS-Abweichung (aufgeklaert) und Communicator-Stack (Stufe 2e)

### 21.1 D-GNSS: keine Abweichung im Rust-Port, die Ursache war ein Fehler im Simulator-Aufbau
- Lokalisierung: Nur Groessen, die vom D-GNSS-Zweig des AHRS abhaengen, wichen ab (TAS/Boden/Kurs bitgleich), ab dem ersten GNSS-Update. Quelltext-Vergleich (`update_diff_GNSS`, `update_GNSS_data`, `update`, Delay-Lines, Verstaerkungen) ergab keinen Unterschied. Daher Konfigurationswerte geprueft: Hook auf `larus_navigator_init` zeigt, dass der Rust-Navigator `GNSS_CONFIG = 1.0` (M9N) erhielt, die C++-Firmware dagegen 2.0 (gemessen: `delay_line::used_length` des C++-AHRS = 8 = D-GNSS-Verzoegerung, bei Rust waere es 30).
- Ursache: Mein Simulator-Patch `gnss_rom_patch` (Abschnitt 20.4) setzte den Standardwert im Flash an einer FEST eingetragenen Adresse der Konfigurationstabelle (`PERSISTENT_DATA` der C++-Firmware, 0x080469f4). In der Rust-Mischfirmware liegt die Tabelle wegen der groesseren Firmware an 0x080469c4; dort blieb GNSS_CONFIG = 1. Die Rust-Firmware lief also im M9N-Modus (30 statt 8 Abtastwerte Verzoegerung), die C++-Firmware im D-GNSS-Modus. Das war KEIN Fehler im Rust-Port und KEIN Fehler im C++-Original (kein neuer Larus-Fund).
- Beleg: Erzwingen von `cfg[3] = 2.0` im Rust-Lauf: 0 von 5932 Zyklen abweichend. Danach Korrektur des Patches (Adresse aus `nm` je ELF, `PD_ADDR` in `run_rp.sh`): Rust-Navigator liest cfg `(0, 0, 1.0, 2.0, ...)`, F9P-Wellenflug, 60 s, 5932 Zyklen: 0 Abweichungen, alle 34 Felder bitgleich zu C++ (Eingaben gleich 5932/5932).
- Der Pruefstand (Host) deckt D-GNSS bereits ab (Fall 12 mit gnss_type und rel_pos_heading, `replay.rs` mit F9pF9p); eine Erweiterung oder neue Mutanten waren nicht noetig, da kein Rust-Fehler vorlag. Der Abschnitt-20.4-Befund ("echter Befund") wird hiermit zurueckgenommen.
- Lehre: Konfigurationswerte der beiden Firmwares im Simulator immer mit einem Hook gegenpruefen (`PROBE_CFG`, `PROBE_AHRS` in `probe_cal.py`).

### 21.2 Communicator-Stack
- Ausmessung der Stack-Rahmen aus `larus_rs.o` (push + sub sp): groesste Rahmen `Navigator::init_at` 1200 B (hielt alle Teilobjekte als Temporaere gleichzeitig), darunter `WindObserver::new` 320 B und `SoaringAverager::new` 308 B (verschachtelt, nur beim Start). Laufzeit-Funktionen (update_at_100hz 96 B, Ahrs::update 128 B u. a.) sind klein; der Mehrbedarf entsteht also beim Initialisieren.
- Aenderung (nur Rust): `Ahrs::init_at` und `WindObserver::init_at` bauen direkt im Zielspeicher (`new()` ruft sie ueber MaybeUninit); in `Navigator::init_at` wird jede Teilstruktur ueber eine eigene `#[inline(never)]`-Funktion geschrieben, die Rahmen ueberlappen sich dann. Groesster Rahmen jetzt 376 B (WindObserver) bzw. 272 B (init_at).
- Messung (Renode, 0xA5-Fuellmuster, Communicator 8192 B): vorher Rust 7184 B belegt / 1008 B frei; nachher 6008 B belegt / 2184 B frei (C++: 5488-5688 B). Mehrbedarf gegenueber C++ von 1,5 KB auf rund 0,3-0,5 KB gesenkt (der 3808-B-Navigator liegt weiterhin im Organizer auf dem Stack, in C++ ebenso gross).
- Nachweis, dass nichts kaputt ging: neue Firmware `navR2.elf`: F9P-Wellenflug 5932 Zyklen und M9N-Wellenflug 14 956 Zyklen je 0 Abweichungen, alle 34 Felder bitgleich, kein HardFault/MemManage. Host-Pruefstand `cargo run -p harness --features cmsis,fma,o0` unveraendert (89 812 abweichende Faelle in beiden Staenden, also keine Verschlechterung; diese Feature-Kombination ist nicht die bitgleiche Konfiguration).

### 21.3 Grenzen
Nur F9P-Modus mit dem Wellenflug und M9N geprueft (F9P mit Kreisflug, X20D, F9P_F9H nicht). Der Host-Pruefstand wurde nicht um relPosNED/Antennenversatz erweitert, weil keine Abweichung vorlag; Antennenwerte standen in den Laeufen auf den Vorgaben (0/0/1,0).
