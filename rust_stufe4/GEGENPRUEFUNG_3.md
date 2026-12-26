# Dritte Gegenprüfung der Rust-Portierung (22.12.2026)

Unabhängige Suche an fw4 (STM32), ESP32-App und Prüfständen, jeder Fund danach einzeln angezweifelt. 44 Funde, alle 44 bestätigt.
Behoben in Commit `7620d23`, Nachbesserungen in `7a9bcac` und `f0e2e8b`. Die Korrekturen sind **nicht auf echter Hardware geprüft**.

**Zu diesem Bericht:** am 26.12.2026 nachträglich aus den Commits zusammengestellt. Die Einzelliste der 44 Funde lag dabei nicht vor,
deshalb sind die Fehler hier nach Stelle zusammengefasst und nicht einzeln nummeriert. Die Zeilenzahl ergibt nicht 44.

## Kurzantwort

Die zweite Gegenprüfung hatte wesentliche Fehler übersehen, darunter einen falschen Pin, mit dem der Staudrucksensor auf der
Sensorbox nie funktioniert hätte. Fertig oder flugtauglich ist die Firmware weiterhin nicht (Liste der fehlenden Teile: `GEGENPRUEFUNG_2.md`).

## STM32 (fw4)

(R) = Renode kann die Behebung nicht prüfen, sie stützt sich auf C++-Code und Referenzhandbuch.

| Bereich | Fehler | Folge | Behebung |
|---|---|---|---|
| I2C | SCL von I2C1 auf PB6 statt PB8 (R) | Staudrucksensor stumm | PB8 wie in `main.h` |
| I2C | nächster Start, während die STOP-Bedingung noch läuft (R) | Start geht verloren | auf Ende von STOP und freien Bus warten |
| Drucksensor | Wandlung ohne Quittung galt als gestartet | alter Wert wird erneut gelesen | Quittung prüfen, einmal wiederholen |
| GNSS | Simulator-Hilfe `GNSS_CFG_OVERRIDE` war auch in der echten Firmware aktiv | zufälliger RAM-Inhalt konnte den Empfängertyp umstellen | nur noch im Wiedergabe-Bau |
| GNSS | Empfängertyp mal gerundet, mal roh verwendet | Zustandsbit passt nicht zum Navigator | einmal gerundet beim Start |
| CAN | Freigabe nach den Interrupts, FIFO-Quittung per Lesen-Ändern-Schreiben (R) | Sperre nach Busfehler geht verloren, Überlauf unbemerkt | Reihenfolge getauscht, Bit allein geschrieben |
| SD | ein Kartenfehler beendete das Log für den ganzen Flug | Rest des Fluges fehlt | Wiederholung, Neuanmeldung, neue Datei; Karte im Betrieb wechselbar |
| SD | Fehlerbit STBITERR nie gelöscht (R) | jeder weitere Block gilt als fehlerhaft | alle Bits löschen |
| SD | HCS-Bit immer gesetzt, auch wenn die Karte CMD8 nicht beantwortet (R) | gegen die SD-Spezifikation, sehr alte Karten starten womöglich nicht | nur nach beantwortetem CMD8 |
| SD | festes Dateidatum | falsche Zeitstempel | Zeit vom GNSS |
| Log | Versionskennung der C++-Firmware im Kopf | Logs falsch zugeordnet | eigene Kennung `fw4-…` |
| ini | Lesefehler galt als Dateiende | halbe Einstellungen gelten als fertig | Datei bleibt für den nächsten Start |
| Absturzbericht | ohne Quelldatei und Ausnahmenummer, vor dem Schreiben gelöscht, Folgeabsturz überschrieb den ersten | Ursache nicht auffindbar | Ursache, Zeit und Datei; gelöscht erst nach dem Schreiben, höchstens 2 Versuche |
| EEPROM | Daten im Format der ersten Firmware wurden gelöscht | Einstellungen und Kalibrierung weg | nichts verändern, Vorgaben benutzen, melden |
| EEPROM | Seitenwechsel im Betrieb | CPU steht 1 bis 2 s | nur beim Start; volle Seite wird gemeldet |
| EEPROM | nach Schreibfehler zweiter Satz auf dieselbe Stelle | vermischte Daten | Stelle überspringen |
| Flash | Zwischenablage für Updates blieb stehen | altes Image könnte später erneut installiert werden | beim Start leeren |

## ESP32-App

| Fehler | Folge | Behebung |
|---|---|---|
| `main` brauchte 52 KB Stack bei 24 KB | Absturz beim Start (auf einem ESP32-S3 beobachtet) | Puffer auf den Heap, Aufbau und Schleife getrennt, Grenze 6000 Byte in der CI (`ci/esp_stack.py`) |
| abgebrochener Download sah vollständig aus | halbe Datei unbemerkt | Content-Length, Verbindung wird beendet |
| abgebrochener Upload bekam Antwort 200, halbe Formulare wurden ausgewertet | falsche Erfolgsmeldung | 408 bzw. 400, nichts auswerten |
| Bluetooth-Server nach einem Fehlschlag bis zum Neustart blockiert, Ende einer fremden Verbindung schaltete die eigene stumm | kein Bluetooth | eigener Server `spp.rs` nach Vorbild von BluetoothSerial |
| WLAN-Treiber blieb beim Umschalten auf Bluetooth im Speicher | zu wenig Speicher | Treiber ganz abbauen |
| ohne NVS kein Passwort | Access Point offen | Zufallspasswort auch ohne NVS |
| SSID und Passwort nicht ausgegeben | Aufkleber-Skript findet nichts | Wortlaut wie im Original |
| Versionskennung der C++-Firmware | Bau nicht erkennbar | Kennung aus dem Git-Stand |

## Prüfstände

- Baufehler, Abbrüche und leere Spuren zählten als bestanden bzw. Mutanten als "erkannt". Jetzt zählen sie als Fehler.
- Stufe 0 lief auf x86 mit 10472 geduldeten Abweichungen. Jetzt auf ARM mit der Forderung: keine.
- Der Flash-Selbsttest lief in keiner CI. Jetzt schon.
- Log-Dateien wurden nicht bis zum letzten Satz geprüft. Jetzt schon, auch nach Ziehen und Stecken der Karte.
- Der Zyklus-Vergleich C++ gegen Rust deckte nur 150 s ab. Jetzt 600 s mit Kreisflug.

## Nachtrag 26.12.2026: der längere Zyklus-Vergleich war rot

Lauf 51936368647: 27364 von 47203 Zyklen abweichend (Luftdichte bis 0,0144 kg/m³, TAS bis 0,20 m/s, Vario bis 0,10 m/s, Wind bis 0,19 m/s),
Druckhöhe in 2 Zyklen bis 0,05 m. Lage, Kurs und Beschleunigungen bitgleich. Ursachen, alle im Prüfaufbau:

1. Renode stürzte ab (Konsole an `/dev/null`), deshalb nur 47203 Zyklen.
2. Im Wiedergabe-Bau laufen keine Sensoren, das Bit `MS5611_STATIC_AVAILABLE` fehlte. Rust maß die Luftdichte dort nie. Die normale
   Firmware setzt das Bit. Vorher fiel es nicht auf, weil die erste Dichtemessung erst nach 198 s kommt.
3. Sehr wahrscheinlich ändert die Druckaufgabe der C++-Firmware den Messwert gelegentlich mitten im Zyklus, nach der Aufzeichnung.

Die Punkte sind am Quellcode hergeleitet und im Prüfaufbau behoben. **Der Beweis steht aus**, bis ein neuer Lauf 600 s ohne Abweichung zeigt.
Bis dahin ist die Dichtemessung nur in den Einzeltests der Stufe 0 gegen C++ verglichen, nicht in der Firmware.

Lauf 51952088618 (alle drei Korrekturen, 14:24 bis 15:15): 60111 Zyklen ohne Absturz verglichen, Luftdichte, TAS, Wind und Vario bitgleich.
Rot blieb er wegen der Druckhöhe in 2 Zyklen. Wahrscheinliche Ursache: der Aufrufer lädt den Druck vor dem Sprung nach `on_new_pressure_data`,
aufgezeichnet wurde er erst am Eingang; dazwischen kann die Druckaufgabe laufen. Jetzt werden die tatsächlich übergebenen Werte
aufgezeichnet und die Fälle mit Zyklusnummer gezählt (`argument_aelter`).

Lauf 51962501457 (2bdc675, mit dieser Änderung): grün. 60111 Zyklen, keine Abweichung. `argument_aelter=1` (Zyklus 36614): der Fall kam vor und
wird jetzt richtig aufgezeichnet. Erwartet waren 2 Fälle wie im Lauf davor; der Zeitpunkt der Druckaufgabe wechselt zwischen den Läufen, deshalb ist
die Erklärung gut gestützt, der zweite Fall des alten Laufs aber nicht einzeln nachgewiesen. Der Lauf prüfte den Stand vor den neuen Teilen
(Befehle, Verbindung, Update, Bluetooth, entkoppelte Messung).

Außerdem war der Nachtlauf vom 23. bis 26.12. rot: ein Mutant war kein gültiges Rust (`as usize <`). Behoben in `dbcaffe`, Nachtlauf steht aus.

## Offen

- jede Hardware; die ESP32-Korrekturen aus dem S3-Probelauf wurden danach nicht mehr auf dem Gerät versucht
- fehlende Teile und Schätzung in Prozent: unverändert, siehe `GEGENPRUEFUNG_2.md` (gesamt etwa 70 %; "SD-Karte im Betrieb einstecken" ist jetzt vorhanden)
