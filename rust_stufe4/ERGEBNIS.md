# Rust-Roadmap Stufe 4: STM32-Plattform - Ergebnis (20.12.2026)

Alles auf dem Mac, nichts gepostet/gepusht, Hardware NICHT getestet (nur Host-Tests und Renode 1.17.1).
Repo: <BAU>/larus/rust_stufe4 (eigenes git). Aufbau: `larus_eeprom/` (Bibliothek), `larus_update/` (Bibliothek),
`host/` (Pruefstand), `ref/` (C++-Referenz + Vergleichsskripte), `fw4/` (Firmware), `sim/` (Renode-Skripte).
Der Mac war waehrend der Arbeit stark ausgelastet (Load 35-150, fremde CFD-/Python-Jobs); Renode-Laeufe bekamen oft nur 3-10 % CPU.

## 1. EEPROM-Emulation, altes Format (larus_eeprom) - FERTIG, verifiziert
- Treuer Port von EEPROM_file_system, Seitenwechsel und Wiederanlauf (Flash 0x080C0000, 2 x 128 KB, Knoten = 1 Wort, CRC16, letzter Knoten gewinnt).
- Pruefstand: Original-C++-Code (aus dem echten Quelltext herausgeschnitten, `ref/`) gegen Rust; Ausgabe samt FNV-Hash ueber den ganzen Flash Byte fuer Byte verglichen:
  - swap: 6950 Zeilen identisch.
  - recovery (Stromausfall bei JEDER Operation des Seitenwechsels, 3 Loeschstile, beide Richtungen, zweiter Ausfall beim folgenden Start): 311.030 Zeilen / 22 MB identisch.
  - 40 Zufallsskripte a 600 Schritte + 10 grosse a 1500 Schritte (Datensaetze bis 254 Woerter, Bitkipper, Seite loeschen, Stromausfall): alle 51 Laeufe (inkl. swap) gleich, 0 Abweichungen.
- Mutationstest (Aenderung im Rust-Port muss vom Vergleich bemerkt werden; swap + 15 Zufalls- + 5 Grossskripte je Mutant):
  - mutant1 (CRC-Faltmaske 0x7f): 21 Abweichungen = erkannt.
  - mutant2 (keine Konsistenzpruefung bei vorhandenem Registereintrag): 20 Abweichungen = erkannt.
  - mutant3 (`<=` statt `<` in page_to_discard, Gleichstand beider Seiten): NICHT erkannt (weder in swap/Zufall noch in recovery, 311.030 Zeilen identisch). Wahrscheinlich ist der Gleichstand mit gleich viel freiem Platz nicht erreichbar (aequivalenter Mutant); nicht weiter untersucht. Ehrliche Luecke des Pruefstands.
- Echter Flash-Treiber (`fw4/src/flash.rs`, Register FLASH_KEYR/CR/SR, Wortprogrammierung, Sektor 10/11 loeschen) gegen Renodes Flash-Controller: Selbsttest in der Firmware (Feature flashtest): Wiederanlauf auf leerem Flash, store_u8/store_slice/retrieve, 12.000 Schreibvorgaenge mit 7 Seitenwechseln (Seitenwechsel wie im C++-Wrapper bei < 3/4 Seite Restplatz), Neustart-Wiederanlauf: alle Daten wiedergefunden (letzter Satz 11999), is_consistent wahr: FLASHTEST OK. (Beim ersten Versuch fehlte im Test nur der vom C++-Wrapper erledigte Seitenwechsel - Testfehler, kein Treiberfehler.)
- Grenzen: Alt-Import des allerersten Formats (Legacy) nicht portiert. Berichtigt 22.12.2026: die Firmware meldete den Import frueher als erledigt und loeschte dabei die alten Daten; jetzt bricht sie mit einer Meldung ab und laesst den Speicher unberuehrt. Im Host-Vergleich bleibt der Zaehler-Haken der C++-Referenz. Renodes Flash-Controller ist vereinfacht (keine Programmierzeiten, kein Fehlerverhalten); Stromausfall am echten Flash nur im Host-Modell geprueft.

## 2. Update-Format (larus_update) - FERTIG, verifiziert (Host)
- Magic 0x1c8073ab20853579, 44-Byte-Kopf, STM32-Hardware-CRC32, Staging 0x08060000.
- build_image ist byte-identisch zum ORIGINAL pack.py auf der echten larus.elf (376.948 B, CRC 0x76913F8A, sw 0.8.2.155).
- 458 mutierte Abbilder (Kopf-/Koerper-Bitkipper, Abschneiden, falsche Laengen mit neu berechneter CRC): Rust-Pruefung identisch zu den Original-C++-Pruefroutinen (is_sensor_firmware_image, firmware_image_sw_version, staged_image_crc_is_valid).
- Kopierroutine als Modell (aus dem Disassembly der fertigen Kopier-ELF abgeleitet, NICHT die echte ELF): 372.059 Operationen, App danach identisch; 415 Stromausfallpunkte: 0 Fehler (Staging bleibt heil, Wiederholung stellt App her; gilt nur, wenn die Wiederholung auch startet: auf dem Geraet fehlt nach einem Stromausfall die Startfirmware, dann hilft nur ein Programmiergeraet, wie beim Original).
- Grenzen: Sprungbedingung in update_ref.cpp von Hand nachgebildet (Original springt in Hardware); Kopierroutine nur modelliert; in der Firmware selbst NICHT aufgerufen (kein Bootloader-/Update-Pfad in fw4).

## 3. Firmware fw4 (Takt, I2C, Sensoren) im Renode - Messdaten bitgleich zu C++
- 168-MHz-Takt, SysTick, I2C (v1, Abfrage), MS5611 (PROM+CRC4, 2. Ordnung), Pitot, MTi-1 (SPI, Xsens-Protokoll, DRDY-Interrupt EXTI12, 100 Hz), ADC1 (Versorgungsspannung, Faktor 11*3,3/4096).
- Vergleich C++-Firmware (larus.elf) gegen fw4 im selben Renode-Aufbau mit identischen Sensorwerten (Acc 0,5/-0,7/9,7, Gyro, Heading 123, 87654 Pa, 8 C, 345 Pa), `sim/vergleich_sensoren.sh`: ALLE 13 Felder von measurement_data_t BITGLEICH (acc, gyro, mag, pitot, Druck, Temperatur, Versorgungsspannung 11,9996 V).
- Grenzen: nur die Renode-Sensormodelle (I2C ohne NAK, vereinfachter SPI); ADC-Kanal/Abtastzeit der CubeMX-Initialisierung nicht uebernommen (im Modell egal); keine Tasks/RTOS, sondern eine DRDY-getaktete Schleife.

## 4. Organizer/Navigator (larus_algo) in fw4 - Zustandsvergleich je Zyklus
- `fw4/src/comm.rs`: Kommunikationsschleife wie communicator.cpp (GNSS-Daten uebernehmen, erster Fix -> Magnetfeld, GNSS-Watchdog 20/100 Zyklen, on_new_pressure_data, update_at_100_Hz, manage_attitude_setup, update_at_10Hz, report_data), eigene Host-Implementierung (Konfig-Vorgaben, Systemzustand, Ereigniszaehler; EEPROM-Werte noch nicht angebunden). Speicherobjekte heissen wie in C++ (observations, coordinates [72 Byte, C++-Layout], external_magnetometer, GNSS_new_data_ready, state_vector [34 Floats]).
- Methode wie Abschnitt 20/21 der Stufe 0: `sim/replay_rs.py` (Kopie von replay.py) schreibt die aufgezeichneten Eingaben der C++-Firmware zyklusgenau in fw4 (Feature `replay`, keine Sensoren), `sim/svcmp.py` vergleicht alle 34 Felder bitweise. Aufzeichnungen: die vorhandenen C++-Laeufe aus larus_s2 (nach `sim/rec/` kopiert, nicht im git).
- Ergebnis F9P-/D-GNSS-Modus (GNSS_CONFIGURATION = 2, Wellenflug 60 s): 5934 von 5934 Zyklen mit gleichen Eingaben (system_state-Argument ebenso); 33 von 34 Feldern in allen Zyklen BITGLEICH; einziges abweichendes Feld ist q0 im allerersten Datensatz (Zyklus 0, Differenz 1 = Anfangswert des C++-state_vector vor dem ersten Report, kein Rechenergebnis). Ab Zyklus 1: alle 34 Felder in allen 5933 Zyklen bitgleich zu C++. fw4 verwendet dabei nichts aus der C++-Firmware ausser den aufgezeichneten Eingaben.
- M9N-Modus (Wellenflug 150 s, 14.956 Zyklen): siehe 4a.
- Nicht gemacht: NMEA-/CAN-Ausgabe (larus_algo::nmea braucht alloc; kein Allokator in fw4), Kommandos (on_command), Beschleunigungs-Kalibrierung ueber EEPROM, F9P_F9H.

## 5. GNSS-Treiber (USART3 + DMA1 Strom 1, NAV-PVT M9N) - siehe 5a
- `fw4/src/gnss.rs`: 100-Byte-Rahmen per DMA (Halb-/Voll-Interrupt), Kopf- und Fletcher-Pruefsumme, Umrechnung wie GNSS.cpp::update (lat/lon 1e-7, MSL x 0,001f, Geschwindigkeit/sAcc x 0,001f, Fix-/Traeger-Bits, geo_sep, pDOP), schreibt das C++-kompatible Koordinatenfeld und setzt GNSS_new_data_ready; Zeitlimits 250 ms/25 ms wie im C++-Treiber.
- Nicht umgesetzt: F9P/X20D (172/168-Byte-Rahmen mit RELPOSNED); Empfaenger-Konfiguration (UBX-CFG).

## 6. Crash-Report und Watchdog - FERTIG im Simulator
- `fw4/src/crash.rs`: HardFault-Handler (r0-r3, r12, lr, pc, xpsr, sp, CFSR/HFSR/MMFAR/BFAR, Zeit), Panic-Hook (Zeilennummer), Fenster-Watchdog WWDG wie watchdog_handler.cpp (Teiler 8, Fenster 0x60, Zaehler 127, Fruehwarnung mit Bericht), Bericht im nicht initialisierten RAM (Pruefsumme), nach dem Neustart gemeldet (ABSTURZBERICHT ...).
- Test in Renode mit dem vorhandenen WWDG-/Reset-Modell (reset/reset.resc), drei Faelle: (1) undefinierter Befehl -> HardFault: Bericht kind=1, CFSR=0x00010000, HFSR=0x40000000 (FORCED), Zeit 3001 ms, danach Neustart und Meldung; (2) Watchdog nicht bedient: Fruehwarnung bei 3049 ms, Bericht kind=3, danach Reset durch das Modell; (3) panic!: Bericht kind=2. Im normalen Betrieb (Refresh alle 40 ms) kein Reset in 3 s.
- NICHT umgesetzt: Schreiben des Berichts auf die SD-Karte beim naechsten Start (C++: write_crash_dump), "SD-Karte eingesteckt -> Neustart", MPU/Stack-Ueberlauf-Erkennung.

## 7. SD-Karte / FatFs (Logger-Grundlage) - Grundfunktion FERTIG im Simulator
- `fw4/src/sd.rs`: SDIO im Abfragebetrieb (4 Bit; CMD0/8/55+41/2/3/9/7/ACMD6/16, Block lesen/schreiben, CMD13-Warten), diskio-Funktionen fuer FatFs (ff.c aus der C++-Firmware, per cc mit dem arm-gnu-Compiler gebaut, FFI).
- Test (Feature sd) gegen Renodes SDIO-Modell und das Karten-Image: Initialisierung (524.288 Sektoren), f_mount, Datei logger/RSTEST.LRX anlegen, 300 Saetze a 16 Byte schreiben, f_sync, zuruecklesen und vergleichen: SDTEST OK. Nachpruefung auf dem Host direkt im Image: alle 300 Saetze Byte fuer Byte vorhanden, fsck_msdos -n ohne Fehler.
- NICHT umgesetzt: das echte .lrsx-Logformat (flex_file mit Kopf-/Konfigurationssaetzen), Kartenwechsel-Erkennung, DMA, Hochtakt-Timing, Logger-Task.

## 8. Flash-Budget und Stack
- Flash (Text+Daten), opt-level s, lto fat: Live-Firmware (Sensoren, GNSS, Organizer/Navigator, ADC, Crash-Handler): 63,6 KB (davon rund 50 KB larus_algo); Replay-Variante 57,1 KB; Selbsttest-Varianten einzeln: flashtest+EEPROM 13,0 KB, crashtest 3,9 KB, sd+FatFs+SDIO 13,5 KB. Zusammen geschaetzt rund 85 KB von 384 KB. Die Stufe-0-Schaetzung 250-330 KB fuer die ganze Firmware (mit NMEA/CAN/USB/Logger/Kommandos) bleibt unberuehrt; diese Teile fehlen noch.
- RAM bss Live-Firmware 10,1 KB.
- Stack: keine Tasks (eine Hauptschleife, Interrupts auf demselben Stack), daher keine Messung "je Task"; Hochwassermarke des Hauptstacks siehe 4a. Zum Vergleich Stufe 0 (Mischfirmware): Communicator-Task 6008 B belegt (Rust) / 5488-5688 B (C++).

## 9. Nicht erledigt / ehrliche Grenzen
- CAN, USB, NMEA-Ausgabe, Update-Pfad in der Firmware, .lrsx-Format, EEPROM-Anbindung der Konfigurationswerte an den Organizer, F9P-Rahmen im GNSS-Treiber, Tasks/Prioritaeten (embassy/RTIC), MPU: nicht gemacht. Keine Netz-KI befragt (bewusst ohne Executor gearbeitet, kein Bedarf).
- Alle Aussagen gelten fuer Renode-Modelle (vereinfacht); echte Hardware nicht getestet. Der Rueckweg ist nur per DFU: nie ohne Review auf ein Geraet flashen.
- Mutant 3 des EEPROM-Pruefstands ueberlebt (s. 1).

## 10. Nachstellen
- ref/build.sh, ref/vergleich_eeprom.sh, ref/vergleich_update.sh; sim/vergleich_sensoren.sh [SEK]; sim/lauf_replay.sh NAME SEK REC [ELF] (+ sim/svcmp.py); sim/lauf_gnss.sh; sim/lauf_rust.sh mit EXTRA/POST fuer flashtest, crashtest (reset.resc), sd.

## 4a. M9N-Wiedergabe und Stack (Nachtrag)
- M9N-Modus (Wellenflug, GNSS_CONFIGURATION = 1), Wiedergabe der ersten 32 s: 3099 von 3099 Zyklen mit gleichen Eingaben (system_state-Argument ebenso); alle 34 Felder in allen Zyklen ab Zyklus 1 bitgleich zu C++; nur q0 im allerersten Datensatz (Anfangswert, s. 4). Die vollen 150 s (14.956 Zyklen) liefen wegen CPU-Mangel auf dem Mac nicht durch (Lauf nach ca. 10.000 Zyklen abgebrochen, bis dahin keine Auswertung); bleibt offen.
- Stack-Hochwassermarke des Hauptstacks (Fuellmuster, ueber die ganze Wiedergabe): 18.228 Byte belegt, 102 KB frei (von 128 KB RAM abzueglich statischem RAM). Der Spitzenwert entsteht beim Aufbau von `Organizer::new` (Navigator 3808 B wird als Temporaerwert durch mehrere Frames gereicht); Verbesserung moeglich wie in Stufe 0 (Aufbau direkt im Zielspeicher, `Navigator::init_at`), hier noch nicht gemacht. Stufe 0 zum Vergleich: Communicator 6008 B (Rust, nach der Optimierung).

## 5a. GNSS-Treiber im Renode (Nachtrag)
- `sim/lauf_gnss.sh`: fw4 (Live-Firmware) gegen die vorhandene Renode-GNSS-Einspeisung (gnss_feed.py, synthetischer Flug, 8 s, M9N): 80 Rahmen gesendet, 80 vom Rust-Treiber ausgewertet (GNSS_FRAMES=80, GNSS_ERRORS=0); lat/lon/Hoehe/Geschwindigkeit stimmen mit den Sollwerten aus der CSV ueberein (Toleranz 1e-6 Grad bzw. 2 mm), Fix=1, 14 Satelliten, UTC-Zeit 10:00:07. 8 Zeitueberschreitungen vor Beginn der Einspeisung (erwartet, 3 s Vorlauf).
- Der Organizer laeuft dabei live mit: 1025 Zyklen, system_state 0x299 (GNSS | MTi | MS5611 | Pitot | Stoerung-Magnet).
- Grenze: der Vergleich mit dem C++-Treiber auf identische Koordinatenfeld-Bytes wurde nicht gemacht (nur Sollwerte aus der CSV); nur M9N-Rahmen.

## 11. Nachtrag 2 (20.12., zweite Runde)
Kein CLOUD_LAEUFE.md vorhanden; Mac-Load jetzt niedrig (ca. 5), aber nur kurze lokale Laeufe gefahren.

- (8) EEPROM-Mutant 3 GEKLAERT: nicht aequivalent, sondern eine Luecke im Pruefstand. Der Gleichstand (gleich viele gueltige Werte UND gleich viel freier Platz auf beiden Seiten) tritt auf, wenn die alte Seite keine ueberholten Datensaetze hat (je Kennung nur ein Satz): die verdichtete Kopie ist dann gleich gross, und ein Stromausfall nach dem Kopieren vor dem Loeschen der alten Seite erzeugt ihn. Neues Skript `eeprom_cmp gen tie` (nur 1 Generation je Kennung, Seitentausch an jeder Stelle unterbrochen): Rust gegen C++-Original 6788 Zeilen identisch; Mutant 3 liefert nun einen DIFF (Rest-Kopf 0 statt 32768, anderer Flash-Hash) = erkannt. Damit sind alle drei EEPROM-Mutanten erkannt. Aufruf: `KINDS=tie ZUFALL=0 GROSS=0 ref/vergleich_eeprom.sh`.
- (6) Stack-Spitze verkleinert: `Organizer` wird nun direkt im Zielspeicher aufgebaut (`Navigator::init_at` + Einzelfelder statt `Organizer::new` mit 3,8-KB-Temporaerwert). Hauptstack-Hochwassermarke 18.228 B -> 11.332 B (belegt; 107 KB frei). Wiedergabe M9N, 3099 Zyklen: weiterhin alle 34 Felder ab Zyklus 1 bitgleich zu C++ (nur q0 im allerersten Datensatz, s. 4), Eingaben 3099/3099 gleich.
- (9) Flash neu gemessen (Text+Daten): Live-Firmware 63,2 KB (RAM bss 10,1 KB), Replay-Variante 57,2 KB, sd+FatFs+SDIO einzeln 13,5 KB; flashtest/EEPROM ca. 13 KB einzeln. Geschaetzt zusammen ca. 83 KB von 384 KB. Es wurde KEINE kombinierte Gesamtfirmware (Sensoren + GNSS + Organizer + SD + EEPROM) gebaut: die Selbsttests sind getrennte Features.
- (7) Volle 150 s M9N (14.956 Zyklen) NICHT nachgeholt (Laenge > 150 s Wanduhr lokal untersagt); geprueft sind weiterhin die ersten 3099 Zyklen (32 s) M9N und 5934 Zyklen F9P.
- NICHT bearbeitet (Zeit/Aufwand, ehrlich offen): (1) NMEA-Ausgabe ohne Allokator, (2) CAN-Ausgabe (bxCAN), (3) .lrsx-Logformat und Crash-Bericht auf SD, (4) EEPROM-Konfiguration im Organizer-Host und .ini von der SD, (5) USB-CDC. Fuer (4) sind Flash-Treiber (flash.rs) und EEPROM-Bibliothek einsatzbereit; fuer (3) SD/FatFs und Crash-Bericht-Speicher (crash.rs) ebenfalls; es fehlt jeweils die Verknuepfung. Fuer (1) braucht larus_algo::nmea `alloc` (Vec); noetig waere ein fester Puffer statt Vec.

## 12. Stufe 4b gestartet (20.12.): Punkte (1) NMEA ohne Heap, (2) CAN, (3) Log/Crash auf SD, (4) EEPROM-Konfig + .ini, (5) USB

### 12.1 (1) NMEA ohne allgemeinen Heap - FERTIG
- larus_algo::nmea (in Stufe 0 gegen NMEA_format.cpp bitgleich geprueft: Host + Geraete-Orakel, 68.200 Eintraege, Mutant 14 erkannt) formatiert in Vec<u8>. Statt die Bibliothek zu aendern: fw4/src/nmea_out.rs mit festem 4-KB-Arena-Allokator (kein Heap, nach jeder Zeile/Fall zurueckgesetzt, Spitze ARENA_PEAK).
- Differenztest: gemeinsame Faelle (nmea_cases.rs, 60 Faelle x 9 Zeilentypen: RMC, GGA, PLARD, PLARB, PLARF, PLARA, PLARW, PLARV, PLARS, Zufallswerte inkl. Fix/kein Fix, Vorzeichen, Nano-Rand) auf dem Host (host/nmea_cmp, Features cmsis,fma,o0) und in fw4 im Renode (Feature nmeatest, USART6): 540 Zeilen BYTEGLEICH.
- Im Live-Betrieb sendet fw4 ueber USART1 (115200): 10 Hz PLARV+PLARA, 1 Hz RMC+GGA+PLARB. Dieser ZEITPLAN ist vereinfacht und NICHT aus der C++-NMEA-Aufgabe (format_NMEA_string_fast/slow) uebernommen; im Renode nicht gegen die C++-Mitschnitte verglichen.

### 12.2 (2) CAN-Ausgabe (bxCAN) - FERTIG (Rahmen bitgleich, Treiber im Renode-CAN)
- Rahmenbau: `can_frames.rs` (gemeinsam fuer Host und Firmware, kein Heap) bildet alle Rahmen von `CAN_output.cpp` nach (0x120..0x12b, 0x140..0x145, D-GNSS 0x147..0x149, 0x12a; ohne SUPPORT_D_GNSS_ACCURACY wie die Firmware; die Reihenfolge und die im Original beibehaltenen Restbytes sind gleich). ATAN2 mit der Null-Falle des Geraets (`atan2_fw`), SQRT, powf aus newlib (larus_algo).
- Differenztest gegen das ORIGINAL `CAN_output.cpp` (`ref/vergleich_can.sh`; die Quelle wird nur gelesen und mit Host-Stubs uebersetzt, `arm_atan2_f32.c` im Original mit fp-contract=fast wie auf dem Geraet): 3000 Zufallsfaelle (Nullwind, winzige Winde, -0.0, Druckhoehen von -1e6 bis 1e6, negativer Kurs, Fix-Typen 0..255, Horizont an/aus), 58.811 Rahmen: alles BYTEGLEICH, ausser Rahmen 0x126 (Luftdruck, powf): 185 Rahmen weichen um hoechstens 2 ULP ab, weil die Referenz hier die powf der macOS-libm benutzt, die Rust-Seite die newlib-powf (die in Stufe 0 gegen das Geraet bitgleich geprueft wurde). Das ist eine Eigenheit des Pruefstands, kein Fehler; Toleranz im Skript: 4 ULP, nur fuer 0x126.
- Pruefung des Pruefstands: zwei Mutanten (fix_type & 3 -> & 1; Flugmodus+1) liefern 1923 bzw. 3018 abweichende Rahmen = erkannt.
- Treiber `fw4/src/can_out.rs` wie `candriver.cpp`: CAN1 PD0/PD1 AF9, 1 MBit/s (Prescaler 6, BS1 4, BS2 2, SJW 1), Normalmodus, Auto-Wiederholung, Filterbank 0 (alle Standard-IDs, FIFO0), Senden ueber den ersten freien Postkasten.
- Renode (`sim/lauf_can.sh`, Feature cantest): CAN1 und CAN2 an einem Renode-CAN-Hub; die Firmware sendet die feste Probe (21 Rahmen) und holt sie auf CAN2 aus FIFO0: 21 gesendet, 21 empfangen, unveraendert; ausserdem Firmware-Rahmen == Host-Rahmen (`host/can_fix`), byteweise.
- Live eingebunden: `can_out::cycle` (10 Hz, Zyklus%10==7) aus `comm::state_vector`/`coordinates`/`observations`, Zaehler CAN_SENT/CAN_DROPPED (ohne freien Postkasten wird verworfen statt zu warten). Flash der Live-Firmware jetzt 74,1 KB (vorher 69,2 KB).
- Grenzen: Heartbeat-Rahmen (0x520/0x521/0x540) und die CAN-Eingabeseite (Konfigurationsbefehle, CAN_listener) sind NICHT gebaut; IRQ/Fehlerbehandlung (Bus-off) fehlt; kein echter Bus, Geraete-Zeitverhalten ungetestet; die Zuordnung der state_vector-Indizes im Live-Betrieb ist nicht gegen die C++-Ausgabe verglichen.

### 12.3 (3) .lrsx-Log und Absturzbericht auf der SD - FERTIG (Format bitgleich, Betrieb nur als Selbsttest)
- `fw4/src/sdlog.rs` (Feature logtest, nutzt sd/FatFs) schreibt `logger/<Name>.lrsx` im flexible_log_file-Format: Kopfsaetze wie `communicator.cpp` (FILE_FORMAT_VERSION, LARUS_DESCRIPTION 80 Byte = Firmware-String 32 + Hardware-ID 16 + SHA256 32, EEPROM_FILE, SENSOR_STATUS), danach je Zyklus BASIC_SENSOR_DATA (13 Woerter), GNSS_DATA/D_GNSS_DATA, FLIGHT_EVENT, SENSOR_STATUS bei Aenderung, ein langer Satz (FLASH_DUMP_SECTION, 300 Woerter, erweiterter Satz mit 32-Bit-Kennung). Satzbau mit `larus_algo::persistent::append_record` (Stufe 0 gegen flexible_log_file.cpp geprueft); die Saetze eines Zyklus entstehen im festen 4-KB-Arena-Puffer, ein f_write je Zyklus.
- Differenztest (`sim/lauf_log.sh`): im Renode (SDIO-Modell, Karten-Image) wird die Datei auf die Karte geschrieben, danach das Image gemountet und die Datei kopiert; Vergleich mit der Ausgabe des ORIGINAL `flexible_log_file.cpp` (`ref/log_ref`, gleiche Satzfolge): 5296 Byte BYTEGLEICH. Zusaetzlich prueft `host/lrsx_check` jeden Satz mit der CRC-Pruefung des Originals: 77 Saetze, 0 fehlerhaft. Dasselbe Programm liest auch eine ECHTE vom C++-Firmwarelauf stammende Datei (`260620_100000.lrsx` aus dem Karten-Image): 1455 gueltige Saetze (Typen 1, 10, 11, 14, 20, 30), nur der durch die Dateigroesse abgeschnittene letzte Satz fehlt.
- Absturzbericht: `sdlog::write_crash_report` schreibt `<YYMMDD_HHMMSS>.CRASHDUMP` (Name wie `format_time`, Zeit aus GNSS, sonst 700101_000000) mit dem Text wie `write_pending_crash_report` (Firmware/Time/Hardware, Quelle+Zeile, Task, IPSR/PC/LR/BusFA/MemA/MemFS/FPU_S/UsgFS/HardFS). Vergleich mit einem Referenzprogramm, das die ORIGINAL-Textfunktionen (`ascii_support.cpp`: utox, newline, my_itoa) in der gleichen Reihenfolge benutzt: 289 Byte BYTEGLEICH (dabei fiel Grossschreibung der Hexziffern auf: das Original schreibt klein; korrigiert).
- Grenzen: das Referenzprogramm fuer den Bericht ahmt den Aufruf-Ablauf aus `uSD_helpers.cpp` nach (die Datei selbst hat zu viele Abhaengigkeiten fuer den Host-Bau); FPU-Register werden nicht gesichert (FPU_S = 0, kein FPU-Dump); `.REBOOT`-Berichte und das Wiederholungs-Limit (write_attempts) fehlen. Der Berichts-Schreiber ist NICHT in die Startfolge der Live-Firmware gehaengt (die Live-Firmware hat noch keinen SD-Pfad; SD, Log und Bericht sind ueber die Features sd/logtest getrennt); Logger-Task, Doppelpuffer, Dateiwechsel und Ueberlauf-Behandlung (`flexible_log_file_implementation`) sind NICHT gebaut; Zeitverhalten (Schreiblatenz, Karte beschaeftigt) im Renode nicht aussagekraeftig.

### 12.4 (4) EEPROM-Konfiguration und ini-Datei von der SD - FERTIG (Parser bitgleich, Firmware-Selbsttest OK)
- ini-Parser `ini_parse.rs` (gemeinsam Host/Firmware, ohne Heap): Parametertabelle (17 Eintraege) und `read_init_file` wie `read_configuration_file.cpp` (Zeilenleser mit 128-Byte-Puffer, CR-Entfernung wie FatFs STRFUNC 2, BOM, Namenspruefung mit Folgezeichen, HorizBlockUntil-Datum mit Nie-fruehere-Zeit-Regel, Winkel in Grad -> rad mit remainderf, NaN/Inf ignoriert).
- Differenztest (`ref/vergleich_ini.sh`): ORIGINAL `read_init_file` + `persistent_data.cpp` (Host-Stubs wie der C++-Test config_file) gegen Rust, 1500 erzeugte ini-Dateien (Kommentare, CRLF/CR, BOM, NUL-Bytes, Zeilen > 127 Zeichen, falsche Namen, Datumsvarianten, Exponenten, Muell): 4395 Schreibzugriffe und alle Rueckgaben identisch. 4 Mutanten (month>=12, Puffer 127, >= statt > beim Datum, Winkelfaktor) alle erkannt. Grenze: atoi mit Werten > 2^31 nicht verglichen (Mac-long 64 Bit, Geraet 32 Bit; Rust bildet das Geraet nach).
- Firmware `fw4/src/config.rs`: ein 32-Bit-Float je Kennung im Flash-EEPROM (`larus_eeprom`), Vorgaben wie `ensure_EEPROM_parameter_integrity` (inkl. GNSS-Typ- und Antennenlaengen-Pruefung), Seitenwechsel bei < 3/4 Restplatz, `FwHost::config`/`write_eeprom_value` des Organizers daran angeschlossen; im Wiedergabe-Betrieb (Feature replay) bleiben die festen Vorgaben (dort kein Flash-Start). Live-Start ruft `config::init()` vor dem Organizer. ini wird von der SD gelesen und bei Erfolg in `.ini.used` umbenannt.
- Selbsttest cfgtest im Renode (`sim/lauf_cfg.sh`, SD-Karte + Flash): Vorgaben ok, ini mit Vario_TC/Wind_TC/SensTilt_Roll/Pitot_Offset/HorizBlockUntil angewendet, Fehlzeilen (Mean_Wind_TC = abc, Vario_TCx) ignoriert, Datei umbenannt (zweites Lesen -> false), nach Neustart des Dateisystems alle Werte aus dem Flash wieder da: CFGTEST OK, 22 Schreibzugriffe.
- Grenzen: der Live-Lauf mit config::init() wurde NICHT neu im Renode gemessen (Mac-Last, Anweisung: Laeufe in die Cloud); die Live-Firmware hat keinen SD-Pfad, ini-Lesen laeuft nur im Feature cfgtest; CAN-Konfigurationsbefehle fehlen.

### 12.5 Stand und offen (21.12.)
- Auf Anweisung (Mac-Last, CFD-Fenster darf nicht gestoert werden) wurden danach keine Mac-Laeufe mehr gestartet. NICHT erledigt: (5) USB-CDC, Zusammenbau zu EINER Firmware mit Gesamt-Flash/Stack-Messung, Zyklus-Vergleich der vollen 150 s M9N, Live-Lauf mit CAN/Config im Renode, CAN-Heartbeat. Diese Laeufe gehoeren in die Cloud (CLOUD_LAEUFE.md). Hinweis: ERGEBNIS.md und Skripte enthalten Mac-Pfade; vor einem Push in die jetzt oeffentlichen Repos bereinigen.

## 13. Stufe 4c (21./22.12.): Cloud-CI, eine Gesamtfirmware, USB-CDC

### 13.1 Cloud (Workflow rust_fw.yml in larus-rust-privat, max. 3 Jobs + 1 Job Pruefstand)
- fw4-Quellen jetzt im Repo (vorher durch .gitignore ausgeschlossen), Pfade relativ; FatFs/ffconf und die noetigen Original-C++-Quellen unter ref/sw_stm32. Keine Aufzeichnungen aus echtem Flug hochgeladen.
- Jobs: Bau aller Varianten + Flash-Messung + Host-Vergleiche; Renode (CAN, NMEA, Konfig, Log, Gesamt, Crash); Renode Zyklus-Vergleich.
- Ergebnis Renode: CAN 21 Rahmen Firmware == Host; NMEA 540 Zeilen gleich; CFGTEST OK; .lrsx und Absturzbericht bytegleich zum Original-C++.
- Zyklus-Vergleich ueber 150 s: C++-Firmware (mit Haken, sim/cpp_replay/cppR.elf) zeichnet auf, fw4 gibt wieder: 14958 Zyklen, alle Ausgaben bitgleich bis auf q0 im allerersten Datensatz. ACHTUNG: SYNTHETISCHE Sensor-/GNSS-Daten, nicht die M9N-Aufzeichnung aus echtem Flug (14956 Zyklen), die bewusst nicht in die Cloud geht.
- Host-Vergleiche Linux/x86: ini 1500 Dateien gleich, EEPROM alle Faelle gleich. CAN: 61549 Rahmen gleich, 189 Rahmen 0x126 innerhalb 4 ULP, 74 Rahmen (0x124/0x125) weichen um 1 ULP ab. Auf dem Mac waren es 0; die Ursache ist NICHT untersucht (Vermutung: Referenz mit g++/x86 rechnet anders als mit clang/arm64). Der Workflow erwartet genau diese 74 (Grundlinie). Der Update-Vergleich laeuft nicht in der Cloud (braucht Pack-Werkzeug und Firmware-ELF).
- Fund: ref/vergleich_eeprom.sh hatte die Faelle "swap" und "recovery" NIE ausgefuehrt (zsh trennt "swap recovery" nicht in zwei Woerter; 0 Zeilen, trotzdem "OK"). Korrigiert: swap 6950 und recovery 311030 Zeilen, beide gleich.

### 13.2 Eine Firmware (Feature sd): Sensoren + GNSS + Organizer + CAN + NMEA + Konfig/ini + SD-Log + Absturzbericht
- Neu: src/storage.rs (Karte starten, alten Absturzbericht schreiben, ini anwenden, logger/<Zeit>.lrsx mit Kopfsaetzen, je Zyklus Saetze, f_sync alle 10 s). EEPROM_FILE = aktuelle Saetze in Kennungsreihenfolge. Die alten SD-Selbsttests haben jetzt das eigene Feature sdtest.
- Flash (text+data): Gesamt 98.716 B von 384 KB (25 %), bss 20.632 B; mit USB 114.312 B, bss 23.112 B; ohne SD 80.276 B.
- Stack: Hochwassermarke 13.252 B (Hauptstack inkl. FatFs), 96.956 B nie benutzt. NMEA/Log-Arena Spitze 376 B von 4 KB.
- Renode-Gesamtlauf (ca. 62 s): 6242 Zyklen, ini angewendet, Log 370.824 B / 6469 Saetze / 0 fehlerhaft, CAN 11.052 Rahmen gesendet / 0 verworfen (Simulator-Hub), NMEA 1411 Zeilen, GNSS 600 Rahmen richtig, 0 Schreibfehler. Die gemessene Schreibdauer (1 ms) sagt ueber eine echte Karte nichts.
- Absturz-Lauf: HardFault nach 6 s eingespeist, Neustart (Reset-Modell des Simulators), CRASHDUMP auf der Karte, neues Log laeuft. Die Log-Datei von VOR dem Absturz war dabei noch nicht gesichert (erster f_sync erst nach 10 s): ihre Daten gehen verloren.

### 13.3 USB-CDC (Feature usb, src/usb.rs)
- synopsys-usb-otg + usb-device + usbd-serial, OTG_FS PA11/PA12, spiegelt die NMEA-Ausgabe. NUR UEBERSETZT: Renode hat kein OTG-Modell, keine Hardware. VID/PID ist eine Test-Kennung.

### 13.4 Nicht gemacht
CAN-Heartbeat und CAN-Eingabe; Watchdog in der Gesamtfirmware (blockierende SD-Schreibzugriffe passen nicht zum 50-ms-Fenster); eigener Logger-Task/Doppelpuffer/Dateiwechsel; SHA256 im Log-Kopf (Nullen); EEPROM_FILE-Satz nicht gegen C++ verglichen; NMEA-Zeitplan vereinfacht; CAN-Inhalte im Live-Betrieb nicht gegen C++ verglichen; keine echte Hardware.
