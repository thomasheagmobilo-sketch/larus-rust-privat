# Rust-Roadmap Stufe 4: STM32-Plattform - Ergebnis (20.12.2026)

Alles auf dem Mac, nichts gepostet/gepusht, Hardware NICHT getestet (nur Host-Tests und Renode 1.17.1).
Repo: /Volumes/Arbeit/bau/larus/rust_stufe4 (eigenes git, Autor thomas).

## 1. EEPROM-Emulation, altes Format (larus_eeprom) - FERTIG, verifiziert
- Treuer Port von EEPROM_file_system, Seitenwechsel und Wiederanlauf (Flash 0x080C0000, 2 x 128 KB, Knoten = 1 Wort, CRC16, letzter Knoten gewinnt).
- Pruefstand: Original-C++-Code (aus dem echten Quelltext herausgeschnitten, ref/) gegen Rust, Ausgabe samt FNV-Hash ueber den ganzen Flash Byte fuer Byte verglichen:
  - swap: 6950 Zeilen identisch.
  - recovery (Stromausfall bei JEDER Operation des Seitenwechsels, 3 Loeschstile, beide Richtungen, zweiter Ausfall beim folgenden Start): 311.030 Zeilen / 22 MB identisch.
  - ca. 60 Zufallsskripte a 600 Schritte und ca. 20 grosse a 1500 Schritte (Datensaetze bis 254 Woerter, Bitkipper, Seite loeschen, Stromausfall): alle gleich.
- Grenzen: Der Import des allerersten Alt-Formats (Legacy) ist nicht portiert (nur Zaehler-Haken). Mutationstest (Features mutant1..3, muessen Unterschiede liefern) ist vorbereitet, aber NICHT gelaufen. Die Zufallsserie mit 40+10 Skripten nach dem letzten Generator-Fix wurde nur mit Zeitlimit teilweise (77 von 81 Dateien) gelaufen, ohne Abweichung.

## 2. Update-Format (larus_update) - FERTIG, verifiziert
- Magic 0x1c8073ab20853579, 44-Byte-Kopf, STM32-Hardware-CRC32, Staging 0x08060000.
- build_image ist byte-identisch zum ORIGINAL pack.py auf der echten larus.elf (376.948 B, CRC 0x76913F8A, sw 0.8.2.155).
- 458 mutierte Abbilder: Rust-Pruefung identisch zu den Original-C++-Pruefroutinen (is_sensor_firmware_image, firmware_image_sw_version, staged_image_crc_is_valid).
- Kopierroutine als Modell (aus dem Disassembly der fertigen Kopier-ELF abgeleitet, NICHT die echte ELF): 372.059 Operationen, App danach identisch; 415 Stromausfallpunkte: 0 Fehler (Staging bleibt heil, Wiederholung stellt App her).
- Grenzen: Sprungbedingung in update_ref.cpp von Hand nachgebildet (Original springt in Hardware); Kopierroutine nur modelliert.

## 3. Firmware fw4 im Renode (Takt, I2C, MS5611, Pitot, MTi per SPI, 100 Hz) - TEILWEISE
- 168-MHz-Takt, SysTick, I2C (v1, Abfrage), MS5611 (PROM+CRC4, 2. Ordnung), Pitot, MTi-1 (SPI, Xsens-Protokoll, DRDY-Interrupt EXTI12, 100 Hz).
- Renode: 3 s virtuell, 222 Zyklen, Systemzustand 0x290 (MTI|MS5611|PITOT).
- Vergleich C++-Firmware gegen Rust im selben Simulator mit identischen Sensorwerten (Acc, Gyro, Heading 123, 87654 Pa, 8 C, 345 Pa): 12 von 13 Feldern von measurement_data_t BITGLEICH (acc, gyro, mag, pitot, Druck, Temperatur - inkl. Vorzeichenregeln). Abweichung: supply_voltage (ADC, C++ 11,9996 V, Rust liest den ADC noch nicht = 0).
- Flash: fw4 derzeit ca. 6 KB (Text 5880 B), RAM 112 B bss. Budget 384 KB; Stufe-0-Schaetzung fuer die Gesamtfirmware 250-330 KB (nicht neu gemessen). Stack pro Task nicht gemessen (derzeit eine Schleife, kein Task-System).

## 4. NICHT erledigt (ehrlich)
- GNSS-UBX-Treiber (USART3+DMA, NAV-PVT -> DGnssCoordinates): Entwurf in fw4/entwurf/gnss.rs, ungetestet und nicht kompiliert (nicht im Modulbaum).
- Echter STM32-Flash-Treiber fuer larus_eeprom::Flash: Entwurf fw4/entwurf/flash.rs, ungetestet.
- Organizer/Navigator-Einbindung (Host-Implementierung, Kommunikationsschleife), NMEA/CAN-Ausgabe, Zustandsvergleich pro Zyklus: nicht gemacht.
- SD/Logger (.lrsx, FatFs-FFI), Crash-Report/Watchdog, USB, CAN: nicht gemacht (Geruest dazu in rust_stufe0/fw).
- Keine Netz-KI befragt. Alle Renode-Aussagen gelten nur fuer die vereinfachten Modelle (I2C ohne NAK usw.).
- Rueckweg ist nur per DFU: deshalb ist das Format (EEPROM, Update) bewusst Byte-genau geprueft; ein Flash auf echte Hardware sollte erst nach Review und Test an einem Entwicklungsgeraet erfolgen.

## 5. Nachstellen
- ref/build.sh, ref/vergleich_eeprom.sh, ref/vergleich_update.sh, sim/vergleich_sensoren.sh [SEK].
