# Zweite Gegenprüfung der Rust-Portierung (22.12.2026)

Unabhängige Suche am Code gegen das C++-Original, danach Prüfung der ersten Gegenprüfung (`GEGENPRUEFUNG.md`).
**Keine Hardware getestet.** Geprüft wurde durch Lesen, Host-Vergleiche und Renode-Läufe in GitHub Actions.

## Kurzantwort

**Nein, die Firmware ist weder vollständig in Rust noch fertig.** Der alte Stand wäre auf der echten Sensorbox nicht gelaufen
(Takt doppelt so hoch wie zulässig). Dieser und die weiteren unten genannten Fehler sind behoben, große Teile fehlen aber noch.

## Warum die Simulation das nicht zeigte

Renode bildet Takterzeugung, Baudraten-Fehler, Dauer von CAN-Rahmen, SPI-Grenzen und Flash-Cache nicht nach. "Läuft in Renode"
ist deshalb kein Beleg für die Hardware. Behebungen, die Renode nicht prüfen kann, sind mit (R) markiert: sie stützen sich auf
den Vergleich mit dem C++-Code und dem Referenzhandbuch.

## Bestätigte und behobene Fehler, STM32 (fw4)

| Nr | Fehler | Folge | Behebung |
|---|---|---|---|
| 1 | PLL für 8-MHz-Quarz, verbaut sind 16 MHz (R) | Kern soll mit 336 statt 168 MHz laufen: startet nicht | N=168, Prüfung beim Übersetzen |
| 2 | CAN: 17-21 Rahmen je Schub, 3 Postkästen, Rest verworfen (R) | Anzeige bekommt nur einen Teil der Werte | Warteschlange mit Sende-Interrupt |
| 3 | CAN: nach Busfehler kein Neuanlauf, kein Lebenszeichen, kein Pull-up (R) | CAN bleibt stumm | Neuanlauf nach 10 s, 0x520/0x521/0x540 |
| 4 | GNSS: ein Störbyte verschiebt alle folgenden Rahmen | keine Position bis zum Neustart | Empfangsregister leeren, 25-ms-Frist |
| 5 | GNSS ohne Fix: alte Geschwindigkeit und Höhe bleiben stehen | falsche Eingaben für die Navigation | wie `report_dead_GNSS` auf 0 |
| 6 | NMEA mit 115200 statt 38400 Baud, USART2 fehlte, falscher Zeitplan, blockierend | Endgerät versteht nichts | 38400, beide Schnittstellen, Zeitplan des Originals, Interrupt |
| 7 | Horizontsperre (`HorizBlockUntil`) gespeichert, aber nie beachtet | gesperrter Horizont wird im Wettbewerb gezeigt | wie `report_horizon_avalability` |
| 8 | Kompassberechnung wird nie aufgerufen | Kompass kalibriert sich im Flug nie | Berechnung nach dem Kreisen |
| 9 | Kompass- und Beschleunigungskalibrierung nicht im EEPROM, Einbaulage ignoriert | nach jedem Start weg, falscher Kurs | Kennungen 50, 51, 53 lesen und schreiben |
| 10 | Einbaulage per ini geändert: gespeicherte Kompass-Matrix dreht nicht mit | falscher Kurs | wie `uSD_handler.cpp` |
| 11 | Fällt der statische Drucksensor aus, steht die ganze Firmware | kein GNSS, kein Log, keine Anzeige | Wiederanlauf nebenher |
| 12 | Pitot gilt nach 30 ms statt etwa 0,5 s als ausgefallen, Bus wird nicht neu gestartet | Sprung im Vario | Ablauf des Originals |
| 13 | Während eines IMU-Ausfalls ruhen GNSS und NMEA | Position fehlt | laufen weiter |
| 14 | Drucksensor wird nach langem Schreibzugriff zu früh gelesen (R) | einzelne falsche Druckwerte | Mindestzeit 9,1 ms |
| 15 | Spannungsmessung auf Kanal 0 statt 10, ADC-Takt zu hoch (R) | falsche Batteriespannung | Kanal 10, Teiler 4 |
| 16 | SPI zur IMU 2,6 MHz (zulässig 2), SD 24 statt 8 MHz, FIFO-Fehler nicht geprüft (R) | Lesefehler | Takte des Originals, Fehlerprüfung |
| 17 | Flash: Cache nach dem Löschen nicht geleert, alte Fehlerbits (R) | EEPROM liest alte Werte | wie die ST-Bibliothek |
| 18 | Mehrere Ereignisse in einem Zyklus: nur das letzte im Log | Log unvollständig | Ringpuffer |

## Bestätigte und behobene Fehler, ESP32

| Nr | Fehler | Folge |
|---|---|---|
| E1 | Bluetooth ohne Gerätenamen und Sichtbarkeit | kein Telefon findet das Gerät |
| E2 | nach WLAN-Aussetzer keine neue Verbindung | jedes Mal Rückfall auf den eigenen Access Point |
| E3 | Access-Point-Passwort aus schwachem Zufall (vor dem Funkstart erzeugt) | Passwort leichter zu erraten |
| E4 | abgebrochener Upload gilt als fertig | Meldung "ok" für eine halbe Firmware |
| E5 | FreeRTOS-Takt 100 statt 1000 Hz | Hauptschleife zehnmal langsamer |
| E6 | nach fehlgeschlagenem Bluetooth-Start meldet der nächste Versuch Erfolg | Bluetooth bleibt aus |

## Fehler in den Prüfständen

- Das öffentliche Repo enthielt ältere ESP32-Bibliotheken als der Arbeitsordner: die CI prüfte nicht den Code, der in die App geht.
  Behoben, der Export kopiert Stufe 3 jetzt vollständig. Der NMEA/Bluetooth-Vergleich lief dort gar nicht, jetzt schon.
- Die ESP32-App selbst wurde nie automatisch übersetzt. Neuer Job `esp.yml` (Bau, Einstellungen, Programmgröße).
- Kein Lauf mit ausgefallenen Sensoren. Neuer Renode-Lauf `stoerung`.

## Testergebnisse nach den Behebungen (GitHub Actions)

| Prüfung | Ergebnis |
|---|---|
| Navigation, C++ gegen Rust, 14958 Zyklen | bitgleich bis auf den Startzyklus (wie vorher) |
| Gesamtflug 60 s | 6242 Zyklen, 11235 CAN-Rahmen, 0 verworfen, 979 NMEA-Zeilen, 0 Log-Fehler |
| Störfälle (Drucksensor, Pitot, IMU, kein Fix, Störbyte) | 11 von 11 Prüfungen bestanden |
| Absturz, Hänger, Konfiguration, Log-Format, CAN- und NMEA-Format | bestanden |
| Host-Vergleiche (CAN, ini, EEPROM, 5 ESP32-Teile) | keine Abweichung |
| ESP32-App | übersetzt, 1,77 von 1,97 MB belegt |

Grenzen dieser Tests:
- Renode sendet CAN-Rahmen sofort. Die Warteschlange war nie mehr als 1 Rahmen tief, das Nachfüllen im Interrupt ist also nicht erprobt.
- Alle (R)-Behebungen und die ESP32-Fehler E1 bis E6 sind nicht im Betrieb nachgeprüft, nur am Code und durch Übersetzen.
- Der Störfall-Lauf wurde nicht gegen den alten Stand gegengetestet.

## Widerlegte Verdachte

- FPU "Flush to Zero" fehle in Rust: wirkt im C++-Original in den Aufgaben ebenfalls nicht (nur FPSCR gesetzt, nicht FPDSCR).
- CAN-Austausch zwischen Upload-Blöcken störe den STM32: die Gegenstelle behandelt ihn unabhängig von der Upload-Sitzung.
- CRASHDUMP ohne Uhrzeit wird überschrieben: macht das Original genauso (Unterschied bleibt: C++ kennt die Zeit meist).
- PWR-Spannungsstufe nicht gesetzt: der Wert nach dem Reset ist bereits der richtige.
- CAN-Zeiten, DMA-Zuordnung, IMU- und Druckformeln: beim Lesen keine Abweichung.
- **Berichtigt (22.12.2026, `GEGENPRUEFUNG_3.md`):** Hier stand auch "Pinbelegung". Das war falsch: SCL von I2C1 (Pitot) lag in
  Rust auf PB6 statt PB8. Der Bus hätte auf der Sensorbox nicht funktioniert; Renode bildet Pins nicht nach.

## Zur ersten Gegenprüfung

Ihre Behebungen (Log nicht überschreiben, Kopf sofort sichern, SD-Zeitlimit, Watchdog, Referenz mit -O3) halten der Prüfung beim
Lesen stand. Den Ausfall des Drucksensors (11), den Neuanlauf nach Busfehler (3) und SD-FIFO-Fehler (16) nannte sie nur als offen,
alle übrigen STM32-Fehler und den ganzen ESP32-Teil hat sie nicht gefunden.

## Was gegenüber dem C++-Original fehlt

STM32:
- Gegenstelle für den ESP32 (`wlan_link_handler`): ohne sie gibt es mit Rust-STM32 weder Web-Oberfläche noch Datei-Download, Upload oder CAN-Brücke
- Firmware-Update über SD, CAN und WLAN samt Kopierroutine und Downgrade-Sperre (nur das Dateiformat ist portiert)
- Empfang von CAN- und NMEA-Befehlen (Einstellungen, Kalibrierkommandos)
- GNSS-Empfänger F9P, X20D, F9H: bei `GNSS_CONFIG` 2, 3 oder 4 kommt keine Position
- externes Magnetometer (kommt über CAN), Mikrofon/ENL, Bluetooth HM19, Sensor-Dump
- LEDs, SD-Karte im Betrieb einstecken, Logdatei-Wechsel nach der Landung, .REBOOT-Bericht, SHA256 im Logkopf
- Übernahme alter EEPROM-Daten, Speicherschutz (MPU), FPU-Fehlerfalle, Fenster-Watchdog
- echte Versionskennung auf CAN (derzeit Platzhalter)

Nicht in Rust: FatFs (`ff.c`), die C-Verbindungsschicht `glue.c`, ESP-IDF mit Bluetooth- und WLAN-Stapel.

## Ungeprüft

- jede Hardware (STM32 und ESP32), Zeitverhalten bei echten SD-Karten, CAN mit echter Gegenstelle
- USB (nur übersetzt), Bluetooth und WLAN der ESP32-App (nur übersetzt)
- Kompassberechnung in der Gesamtfirmware (Testflug kreist nicht; die Rechnung selbst ist im Host-Vergleich)
- Langzeitlauf über mehrere Stunden

## Schätzung in Prozent (Ermessen, keine Messung)

| Teil | portiert | auf Hardware belegt |
|---|---|---|
| Navigations-Algorithmen | 95-100 % | 0 % |
| STM32-Plattform und Aufgaben | etwa 55 % | 0 % |
| ESP32-App | etwa 90 % | 0 % |
| Gesamt | etwa 70 % | 0 % |
| Reif für einen Flug | nein | - |

Nächster sinnvoller Schritt: Start auf einer echten Platine mit Debugger (Takt, UART, CAN), bevor weitere Teile portiert werden.
