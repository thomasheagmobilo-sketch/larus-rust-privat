# Gegenpruefung (adversarial) der Rust-Firmware fw4 - 22.12.2026

Pruefer: Claude Opus 5.5 (laut Systemprompt, Modell-ID claude-opus-5-5). Methode: Code von fw4 gegen das C++-Original gelesen,
jeden Verdacht zuerst zu widerlegen versucht (Disassembly, Rechnung, Lauf), nur Bestaetigtes geaendert. Keine Hardware; Renode-Laeufe
nur in GitHub Actions (Runs 51051760718 und 51057277407, zuletzt alle Jobs gruen), lokal nur kurze Uebersetzungen mit nice -n 19 / -j 2.

## Bestaetigt und behoben

| Nr | Fund | Beleg | Behebung |
|---|---|---|---|
| F1 | Log wird ueberschrieben: `larus_log_open` nutzte FA_CREATE_ALWAYS mit Zeitstempel-Namen. Ohne GNSS-Fix heisst jede Datei `700101_000000.lrsx` -> jeder Neustart loescht das Log des letzten Starts. Das C++-Original haengt `_01.._99` an ("never overwrite a file", uSD_handler.cpp). | Code + C++-Vergleich; neuer CI-Test: vorhandene `logger/260620_100000.lrsx` bleibt unveraendert, Firmware schreibt `260620_100000_01.lrsx` (OK). | `_NN`-Suche wie C++ (`larus_exists`/f_stat), dazu FA_CREATE_NEW. |
| F2 | Loggerverlust in den ersten 10 s: erster f_sync erst nach 1000 Zyklen; bis dahin hat die Datei im Verzeichnis die Laenge 0. | CI-Absturzlauf vorher: Datei vor dem Absturz `Saetze 0` (leer). Nachher: 418 Saetze, alle CRC-gueltig. | f_sync direkt nach den Kopfsaetzen, danach alle 500 Zyklen (5 s; C++ "about every 6s"). |
| F3 | SD-Schreib-Busy: Warten auf "tran" mit 1000 CMD13-Abfragen. Ein CMD13 dauert bei 24 MHz ca. 7 us (48 Bit + max. 64 Takte NCR + 48 Bit Antwort) -> Abbruch nach ca. 7-10 ms. Die SD-Spezifikation erlaubt 250 ms (SDHC) / 500 ms (SDXC). Ein Fehler beendet das Log fuer den ganzen Flug. | Nur Rechnung (Renode-Karte hat kein Busy). | Zeitlimit 500 ms ueber millis(). |
| F4 | Kein Watchdog in der Gesamtfirmware (`wwdg_init` nur im Feature crashtest). Ein Haenger (z. B. unbegrenzte SPI-Warteschleife `mti::xfer`, Lockup bei Fehler waehrend des Stapelns) legt das Geraet bis zum Stromabschalten still. | Code. | IWDG, Teiler 64, Nachladewert 4095: 8,2 s nominal (LSI 17-47 kHz: 5,6-15,4 s), laenger als Flash-Sektor-Loeschen (max. 2 s) und SD-Zeitlimits. Bedient im 100-Hz-Zyklus, in der Sensor-Neustartschleife, in delay_ms und im Flash-Warten. Nach IWDG-Reset (RCC_CSR.IWDGRSTF) Bericht kind=4 auf die Karte. CI "haenger" (Endlosschleife ab Zyklus 600): 5 Neustarts in 60 s = IWDG wirkt; "gesamt": genau 1 Start = keine Fehl-Resets. Nicht pruefbar: kind=4-Meldung (Renode setzt IWDGRSTF nicht). |
| F5 | Die 74 CAN-ULP (0x124/0x125, nur x86): kein Rust-Fehler, sondern die Referenz. `arm_atan2_f32.c` wurde mit -O1 gebaut; GCC bildet FMA erst ab -O2 (arm-none-eabi-gcc 14.3: -O1 0 vfma, -O3 54 vfma). Das Geraet baut Math_functions mit -O3 (mit FMA); clang (Mac) fusioniert auch bei -O1, deshalb dort 0. | x86-Referenz mit -O3: 0 echte Abweichungen (vorher 74); Mac weiterhin 0. Alle Unterschiede lagen im Richtungswert (atan2). | build_can.sh: atan2 mit -O3; Grundlinie "74" im Workflow entfernt. |
| F6 | Pruefstaende melden OK ohne zu pruefen: (a) `vergleich_eeprom.sh` meldet "OK (0 Zeilen)" mit Exit 0, wenn das Werkzeug fehlt (vorgefuehrt mit BIN=/nicht/da). (b) `ci/renode.sh` akzeptierte die Log-Pruefung, sobald irgendeine Datei "fehlerhaft 0" meldete - auch eine leere; genau so blieb F2 unbemerkt. | Lauf des alten Skripts; CI-Artefakt. | (a) leere Laeufe = Fehler; (b) jede Datei braucht Saetze > 0 und 0 Fehler; zusaetzlich Tests F1/F4. |

Commits (lokal und im Repo): fw4-Funde F1-F4, Pruefstaende F5/F6, CI-Haenger mit Reset-Modell.

## Widerlegt bzw. ohne Befund

- Wettlauf GNSS-DMA/Schleife: Disassembly der Gesamtfirmware: erst `FULL` laden, dann Strom abschalten, dann memcpy aus `RX` - Reihenfolge stimmt. (Abgesichert nur durch das Compilerverhalten mit Relaxed-Atomics; Acquire waere sauberer, nicht geaendert.)
- Interrupt-Prioritaeten: keine gesetzt, alle 0 -> keine Verschachtelung. ISRs (SysTick, DMA1_Stream1, EXTI15_10, WWDG) aendern nur Atomics/Flags; kein gemeinsamer nicht-atomarer Zustand ausser dem Absturzbericht in Fehlerpfaden.
- Speicher: Gesamtfirmware 100,4 KB Flash (Sektoren 0-6 von 384 KB), bss 20,6 KB, Stack-Hochwasser 13,2 KB, 97 KB nie beruehrt. Kein MPU/Stackwaechter: ein Ueberlauf wuerde .uninit/.bss still ueberschreiben; bei 7-fachem Abstand praktisch ausgeschlossen, Restrisiko bleibt (mit IWDG kein Dauerhaenger mehr).
- Update/Rueckweg: fw4 loescht nur Sektor 10/11 (EEPROM), beruehrt weder Zwischenablage 0x08060000 noch Option-Bytes (kein OPTCR-Zugriff) -> der ROM-Bootloader (DFU) bleibt erreichbar. EEPROM-Format bytegleich -> Konfiguration uebersteht den Wechsel in beide Richtungen. IWDG ist Software-Modus (jeder Reset stoppt ihn). Beim Debuggen DBGMCU-Freeze nicht gesetzt (Haltepunkte > 8 s fuehren zum Reset).
- EEPROM/Stromausfall: Pruefstand nachgefahren (swap 6950 Zeilen gleich; in CI alle Faelle gleich). Flash-Loeschen blockiert bis 2 s - wie in C++ (eine Flash-Bank).
- Zyklus-Vergleich 150 s (synthetisch): weiterhin 1 Abweichung (q0 im ersten Datensatz) von 14958 - die Aenderungen beeinflussen die Rechnung nicht.

## Nicht bestaetigt / offen (nicht behoben)

1. Blockierende Ausgaben im 100-Hz-Zyklus (wichtigstes Restrisiko): NMEA per Busy-Wait - 1-Hz-Zyklus RMC 73 + GGA 76 + PLARB 17 Byte = 166 Byte = ca. 14,3 ms bei 115200 Bd, also laenger als der 10-ms-Zyklus; 10-Hz-Zyklus ca. 5,7 ms; dazu SD-Schreiben/f_sync synchron. Bis ca. 20 ms nur Zittern. Bei groesserem Stau: falls DRDY ein Pegel ist und die Pipe-Status-Abfrage nur die naechste Nachricht meldet, kommt keine neue Flanke -> `wait_drdy` (15 ms) -> "MTi Ausfall" -> Neustart aller Sensoren (mind. 0,6 s ohne Daten). Haengt vom MTi-Verhalten ab, nur an Hardware pruefbar. Empfehlung: USART1 per DMA, SD in einen eigenen Kontext niedrigerer Prioritaet (RTIC/embassy).
2. Absturz: das C++-Original schliesst das Log vor dem Absturzbericht (uSD-Task); fw4 setzt sofort zurueck -> bis 5 s Verlust.
3. SDIO im Abfragebetrieb bei 24 MHz ohne DMA: FIFO-Ueber-/Unterlauf durch Interrupts auf echter Hardware moeglich (RXOVERR/TXUNDERR werden nicht ausgewertet, nur Zeitlimit). Nur an Hardware pruefbar.
4. Faellt der MS5611 dauerhaft aus, laeuft nur die Neustartschleife (kein Organizer/CAN/NMEA/USB); USB wird nur in der Messschleife bedient.
5. Nicht geprueft: USB-CDC (kein Renode-Modell), echte Kartenlatenzen, CAN-Bus-off, Meldung kind=4 nach IWDG-Reset, alles auf echter Hardware.

## Hinweis zum Ablauf

Das vorhandene `~/gh_auftrag.sh` schrieb die Historie mit git filter-branch um und pushte mit --force-with-lease. Fuer diese Pruefung ersetzt durch einen normalen Push (alte Fassung: `~/gh_auftrag.sh.bak-gegenpruefung`). Kein Force-Push, nichts zu larus-breeze, nichts auf dem Pi.
