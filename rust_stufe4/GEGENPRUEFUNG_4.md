# Vierte Gegenprüfung (26.12.2026)

Neun Agenten haben den Zweig mit den bisher fehlenden Teilen nur gelesen und mit dem C++-Original verglichen: GNSS, Messschleife, SD/Log,
WLAN-Verbindung, Update/Flash, CAN/NMEA, EEPROM, Absturz/Bluetooth/Mikrofon, Aussagekraft der Tests. Die Funde wurden danach am Quelltext
nachgeprüft. **Nichts davon lief auf echter Hardware. Die Firmware ist nicht flugtauglich.**

## Behoben

| Schwere | Fund | Jetzt |
|---|---|---|
| kritisch | GPS_RESETN (PD15) blieb auf 0: der GNSS-Empfänger wäre auf dem Gerät nie gestartet. Der Simulator hat diesen Pin nicht. | freigegeben; Prüfpunkt im Simulator |
| hoch | Nach Lagekalibrierung oder neuen Einbauwinkeln stand die gedrehte Kompass-Matrix bis zur Landung nur im RAM | sofort gespeichert |
| mittel | Reset-Merker vor der Kopierroutine nicht gelöscht: nach gescheiterter Kopie endlose Neustarts möglich | vorher gelöscht |
| mittel | verlangter Neustart mitten in einem Kartenzugriff, Log nicht geschlossen | nur vorgemerkt; Log schließen, 100 ms warten, dann Neustart (Frist 3 s) |
| mittel | GNSS_DATA im Log mit 13 statt 14 Worten; die Vergleichsreferenz gab selbst 13 vor | 14; Referenz nimmt `sizeof` des Original-Typs |
| mittel | Kartenpause über 0,5 s brach die Log-Datei ab, bis 5 s Daten fehlten | Schreiben wartet bis 10 s, Messung läuft weiter; nach einem Fehler wird dieselbe Karte neu angemeldet und die Datei geschlossen |
| mittel | Karte ohne lesbares Dateisystem: Logger gab auf, Formatieren über WLAN unmöglich | bleibt angemeldet und wartet |
| mittel | neue Log-Datei brauchte jedes Mal einen aktuellen Fix | nur der erste Fix nötig |
| mittel | CAN nach Busfehler tot, solange die IMU ausfällt; Drücke und Spannung standen dann still | laufen aus der Warteschleife weiter |
| mittel | CAN-Brücke meldete nach einer Pause der Hauptschleife fälschlich "Bus belegt" | Wartezeit zählt nur, solange geprüft wird |
| mittel | gleiche Versionsnummer: ein neuer Bau galt als schon installiert | Bauzähler im letzten Byte |
| niedrig | Alt-Import löschte die alten Einstellungen auch nach einem Schreibfehler | alte Seite bleibt, zweiter Versuch |
| niedrig | klemmender I2C-Bus hielt die Messung 25 bis 30 ms an | Zeitlimit 2 ms, keine Wiederholung |
| niedrig | Rest des Zwischenspeichers fehlte am Ende der Log-Datei; Fehlerzähler zu früh gelöscht; Karte ziehen ohne offene Datei unbemerkt; Absturzbericht einer anderen Firmware; CAN-Werte 70 ms alt; Zähler für verlorene Rahmen und Mikrofonsätze; Karten-LED; Quarz- oder PLL-Ausfall lief still weiter; Logger durfte vor dem Update-Neustart noch eine Datei öffnen | an das Original angeglichen |
| Vorsorge | SPI-Pause zur IMU, wartende IMU-Nachricht ohne neue Flanke, Reste im SDIO-FIFO | abgefangen; nur auf dem Gerät zu bestätigen |

## Prüfstand

- Drei Prüfpunkte in `ci/renode.sh` konnten nicht rot werden: `chk "... $(wc ...)" $?` wertet den Ausgang von `wc`/`grep`. Die alten Ausgaben
  wurden neu ausgewertet, die Ergebnisse stimmten. Behoben.
- Fehlende Messwerte gelten jetzt als Fehler; Grenzen für CAN, NMEA und Log enger; ein Störbyte muss 1 bis 2 GNSS-Fehler ergeben.
- Der nachgebildete DMA-Merker (HTIF) bleibt wie auf dem Chip stehen, bis er gelöscht wird.
- Renode liest das Steuerbit HTIE nicht zurück; es wird jetzt nachgebildet. Eine erste Fassung der Zusatzprüfung hielt den Empfang deshalb für
  abgeschaltet, alle Läufe mit GNSS wurden rot (Fehler im Prüfstand, nicht in der Firmware).
- `stoerung` erkannte einen Neustart nicht (ohne Boot-Alias bleibt die CPU danach stehen): Zyklen und PD15 am Ende werden mitgeprüft.
- Neu: Testfall `karte` (jedes Schreiben scheitert, bis die Karte neu angemeldet ist); `update` läuft jetzt auch in der Cloud.
- Weiter ohne Test: SPI/DMA der WLAN-Verbindung, CAN-Empfang im Betrieb, F9P/F9H/X20D, CAN-Busfehler, Kartenschalter, I2C ohne Antwort.

## Bewusste Abweichungen vom Original

- kein FPU-Fehler-Interrupt, kein Tracealyzer
- Watchdog: IWDG 8 s und Wächter im SysTick 2 s statt WWDG 50 ms
- GNSS: 10 ms Ruhepause nach einem kaputten Rahmen
- Mikrofon ohne FMA (höchstens 0,027 dB über -100 dBFS)
- Ordner `logger` wird angelegt, wenn er fehlt; freier Kartenplatz wird nur beim Start gezählt; EEPROM-Auszug in einem Zug geschrieben
- eine erst nach dem Start erkannte Karte: die ini wird nicht sofort gelesen; das Einstecken am Boden startet die Box neu, dann schon
- USB nur mit eigener Bauvariante
- Version 0.9.0: zurück zur C++-Firmware nur mit höherer Versionsnummer oder Programmiergerät

## Nur auf dem Gerät zu klären

- STACK_FREE_MIN, SD_RETRIES (SDIO ohne DMA, FIFO reicht für etwa 32 µs), Formatieren großer Karten (vielleicht länger als 60 s)
- Stromausfall während der Kopierroutine macht die Box unbrauchbar, bis ein Programmiergerät hilft. Das ist beim Original genauso.

## Ergebnis der Tests

Firmware-Stand ce413af, Simulator Renode 1.17.1 (kein Beleg für echte Hardware):

- Einzeltests grün, alle 16 Varianten bauen (vollständige Firmware 167.788 Byte Flash, 80.344 Byte RAM)
- grün: stoerung, gesamt, langsam, crash, haenger, update, log, cfg, can, nmea, flash
- `karte`: Wiederholung mit angepasster Prüfung 8 von 8 grün. Im ersten Lauf waren 7 von 8 Punkten grün. Die erste Datei endet nach dem Schreibfehler mit einem abgeschnittenen Satz, alle 4169 davor sind gültig, die
  zweite Datei ist vollständig. Das ist bei einem gescheiterten Schreibzugriff unvermeidbar; der Test lässt es jetzt für genau diesen Fall zu.
