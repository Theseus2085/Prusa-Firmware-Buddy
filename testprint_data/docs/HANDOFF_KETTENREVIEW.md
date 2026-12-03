# HANDOFF — Kettenprüfung Filamentdurchmesser-Regelung (Sensor → Düse)

Stand: 2026-12-03 · Übergabe an einen Agenten ohne Vorkenntnisse (Claude Code) auf einer
**Remote-Maschine**. Grundlage sind allein die beiden GitHub-Repos (Abschnitt 1); alle Pfade
sind relativ zu dem Ordner, in dem die beiden Klone liegen.
Sprache für den Nutzer: Deutsch · Code, Commits und Bezeichner: Englisch.

Kennzeichnung im ganzen Text:
**[CODE]** = heute im Code nachgelesen · **[DATA]** = heute aus den Testdruck-Daten berechnet ·
**[MODELL]** = aus einer Modellannahme abgeschätzt, nicht direkt gemessen ·
**[NOTIZ]** = aus früheren Aufzeichnungen, heute nicht neu geprüft.

---

## 0. Prompt (zum Einfügen)

```text
Du arbeitest auf einer Remote-Maschine ohne Vorkenntnisse. Falls noch nicht geschehen, klone
beide Repos in denselben Ordner und ändere die Namen nicht:
  git clone -b 3_sensor_module https://github.com/Theseus2085/Prusa-Firmware-Buddy.git
  git clone https://github.com/Theseus2085/sensor-module.git

Lies zuerst Prusa-Firmware-Buddy/testprint_data/docs/AGENTS.md (Projektreferenz — wird nicht
automatisch geladen) und danach
Prusa-Firmware-Buddy/testprint_data/docs/HANDOFF_KETTENREVIEW.md vollständig.

Auftrag: Prüfe die komplette Regelkette für den Filamentdurchmesser erneut — von der
Messwertaufnahme im Sensor-Modul (sensor-module/src/main.cpp: ADC-Oversampling,
Kalibrier-Interpolation, Clamping, Payload, CRC, I2C-Slave) über die Druckerseite
(lib/Marlin/Marlin/src/feature/filwidth.cpp und module/planner.cpp: I2C-Poll, CRC/Version,
Decode, Margin-Gate, Einordnung mit Zielposition, Positions-Tracker mit Rückzug-Ausgleich,
Pop, Lookahead-Integral mit Zwei-Schritt-Integration, ±20-%-Clamp,
apply_filament_width_sensor, e_msteps-Rundung) bis zur Düse (räumliche Zuordnung:
Planer-Koordinate gegenüber tatsächlich gefördertem Filament) — Zeile für Zeile gegen den
Code und gegen die Daten des Testdrucks.

Die Angaben im Handoff nicht blind übernehmen: jede Zahl und jeden Schluss selbst
nachrechnen (Skripte: Prusa-Firmware-Buddy/scripts/print_analysis/; Daten:
Prusa-Firmware-Buddy/testprint_data/ — Scripts in einer Kopie des Ordners testdruck1
ausführen, damit das Archiv unverändert bleibt) und Fehler im Handoff ausdrücklich benennen.

1. Die heutigen Commits prüfen: 3ab15cf6fd (Zwei-Schritt-Integration in planner.cpp) und
   scripts/pipeline_test.py T20; 67cc39cd5e und 26469b627b enthalten nur Analyseskripte.
2. Die offenen Befunde (Handoff Abschnitt 4) bestätigen, präzisieren oder widerlegen —
   vor allem Planer-Vorlauf und float32-Drift.
3. Die ganze Kette auf weitere systematische Fehler durchsuchen: Einheiten, Vorzeichen,
   Off-by-one, Rundung, Reihenfolge im Planer-Block, ISR-Kontext, Verhalten bei
   Retract/Prime/Travel/Layerwechsel/Watchdog/Kaltstart.
4. Alles, was das Paper über den Testdruck sagt (Handoff Abschnitt 5), daraufhin prüfen,
   was firmware-intern und was physisch gilt.

Ausgabe: Deutsch. Je Befund Evidenz (Datei:Zeile bzw. Rechnung/Daten), Größe,
Fix-Vorschlag; sauber getrennt nach gesichert / geschätzt / unverifiziert.

Regeln: Firmware-Änderungen erst als Vorschlag mit Begründung, Umsetzung nach meiner
Freigabe; ich flashe selbst. Commits auf Englisch mit Beschreibung, danach pushen.
Keine I2C-Transaktion im ISR-Kontext. Keine Elemente, die ich nicht verlangt habe.
```

---

## 1. Arbeitsumgebung

**Grundlage sind zwei öffentliche GitHub-Repos — mehr braucht es nicht.** Beide in denselben Ordner klonen, die Namen nicht ändern; alle Pfade in diesem Handoff sind relativ zu diesem Ordner.

| Repo | Klonen | Stand |
|---|---|---|
| Firmware des Druckers (Fork von `prusa3d/Prusa-Firmware-Buddy`) | `git clone -b 3_sensor_module https://github.com/Theseus2085/Prusa-Firmware-Buddy.git` | Gabelpunkt `77255c9c85` (offizielles 6.3.3; im Klon enthalten). Letzter Commit mit Codeänderung: `3ab15cf6fd` (Build 6.3.3-SENS1+10114). Danach folgen nur Skripte unter `scripts/` und der Ordner `testprint_data/`. Alles gepusht, Arbeitsbaum sauber |
| Sensor-Modul | `git clone https://github.com/Theseus2085/sensor-module.git` (Branch `main`) | `947ed86` (FW 0.7.1) |

Keine Submodule, kein LFS — ein einfacher Klon genügt.

Pushen braucht Zugangsdaten, die auf der Remote-Maschine nicht vorhanden sind: Ergebnisse zuerst als Vorschlag bzw. Patch; committen und pushen nur, wenn der Nutzer Zugangsdaten gegeben hat.

Werkzeuge: Python 3 mit `numpy` und `matplotlib` (Tests und Analyseskripte; der Rest ist Standardbibliothek) — je nach Maschine `python3`. PlatformIO nur für das Sensor-Modul. Der Firmware-Build ist für diese Prüfung optional.

Tests (im Firmware-Klon): `python scripts/pipeline_test.py` → 60/60; `python scripts/test_segment_gcode.py` → 71/71 (beide am 03.12.2026 auf dem Rechner des Nutzers grün).

Build (optional, im Firmware-Klon): `python utils/build.py --preset mk4 --build-type release --bootloader no --version-suffix=-SENS1+<rev-count> --version-suffix-short=+<rev-count>`
Buildnummer = `git rev-list --count HEAD`, Commit vor dem Build; Produkte in `build/products/`. Der Befehl ist nur auf dem Rechner des Nutzers erprobt (Windows, einige Minuten bei warmem Build-Ordner); ein Kaltstart auf einer anderen Maschine ist nicht erprobt — Toolchain siehe README des Repos. Build 10114 gehört zum Commit `3ab15cf6fd`. Ein Neubau von HEAD trägt eine höhere Nummer (nach `3ab15cf6fd` kamen nur Skripte, Daten und Dokumentation dazu); der Code ist derselbe wie in 10114.

Firmware-Stand auf dem Drucker **[NOTIZ]**: 6.3.3-SENS1+10105 (geflasht 2026-11-16). Build 10114 liegt lokal beim Nutzer als `.bbf` bereit und ist **nicht geflasht** — Flashen macht nur der Nutzer.

Diff ab Gabelpunkt: liegt als Kopie bei (`testprint_data/docs/`, vorletzte Zeile der Tabelle) oder im Klon neu erzeugen: `git diff 77255c9c85 HEAD -- . ':!testprint_data'` bzw. mit `-w`. Ein im Klon neu erzeugter Diff ist inhaltsgleich mit der Kopie; nur die Abkürzungen in den `index`-Zeilen sind kürzer (Git richtet sie nach der Zahl der Objekte im Repo) — beim Vergleichen diese Zeilen ausklammern, z. B. mit `grep -v '^index '`.

**Zusätzlich im Firmware-Klon: der Ordner `testprint_data/`** (seit dem 03.12.2026 getrackt, auf Wunsch des Nutzers, als Ganzes entfernbar — `git rm -r testprint_data`). Er enthält alles, was kein Quellcode ist: die Testdruckdaten, Ergebnisse, Erklärungen und Doks. Datei für Datei:

| Datei (unter `testprint_data/`) | Was sie ist |
|---|---|
| `testdruck1/testdruck1_kurz_raw.log` | vollständiger USB-Mitschnitt: 18.169 FWLOG-Zeilen (eine je Planer-Block mit E-Bewegung, auch Rückzüge) + 240 `FilWidth RX`-Zeilen (Live-Sensorwert, alle 5 s, ohne Zeit und Position) + Statuszeilen. Jede Datenzeile trägt das Präfix `FWLOG,` (= 10 Kommafelder); die ersten 12 stehen vor der Kopfzeile, die der Drucker bei `M407 L1` ausgibt (Rohlog-Zeile 345) |
| `testdruck1/testdruck1_kurz_fwlog.csv` | 18.140 Zeilen, 9 Spalten: textidentisch mit den ersten 18.140 Rohlog-Zeilen (also samt der 12 vor der Kopfzeile); die letzten 29 Rohlog-Zeilen fehlen (beim Logging-Stopp ausgegeben). Grundlage aller Auswertungen |
| `testdruck1/testdruck1_kurz_clean.csv` | bereinigte Menge: 14.360 Extrusionsblöcke (`msteps_raw > 0`) ab Zeile 2906, 11 Spalten — die 9 der FWLOG-CSV, `msteps_corr` heißt hier `msteps_corr_signed` (Vorzeichen aus `msteps_raw` wiederhergestellt), dazu `zone` und `direction`. Identische Datei in `Messergebnisse_Testdruck1/` |
| `testdruck1/testdruck1_kurz.gcode` | der gedruckte G-code, 681.389 Bytes, byteidentisch zum Drucklauf; Nachbearbeitung durch `scripts/segment_gcode.py` v1.3.1 |
| `testdruck1/probekoerper-reduced.3mf` | 3MF-Vorlage des Drucks |
| `testdruck1/versuch1_abgebrochen/` | Rohlog und CSV des abgebrochenen 1. Versuchs (167 Zeilen, alle 1,75/1,75 mm) |
| `testdruck1/AUSWERTUNG_TESTDRUCK1.md` | Detailauswertung vom 17.11.2026 |
| `testdruck1/auswertung_*.png` | 10 Graphen der Auswertung: Durchmesser, Korrektur, Regelgesetz, Richtung, Zonen (2), Microsteps, XY-Karte, Fehler mit und ohne Glättung |
| `testdruck1/graph_*.png`, `testdruck1/delay_overlay.png` | 5 Graphen der Erstauswertung vom 16.11.2026; Overlay der Delay-Messung vom 03.12.2026 |
| `Messergebnisse_Testdruck1/` | Ergebnisordner fürs Paper: `ZUSAMMENFASSUNG_TESTDRUCK1.md`, `AUSWERTUNG_TESTDRUCK1.md`, `testdruck1_kurz_clean.csv`, `Graphen/` (10 PNG, dieselben wie `auswertung_*.png`) |
| `docs/` | Snapshots vom 03.12.2026: `AGENTS.md` (Projektreferenz — zuerst lesen), dieses Handoff, `RUNBOOK_TESTDRUCK.md` |
| `docs/firmware_changes_full.diff`, `docs/firmware_changes_full_nowhitespace.diff` | Projekt-Diff ab Gabelpunkt `77255c9c85` bis zum Stand dieses Handoffs, ohne `testprint_data/`: 41 Dateien, 695 KB bzw. 408 KB. Die `-w`-Fassung ist besser lesbar — planner.cpp/temperature.cpp sind großteils Umformatierung |
| `README.md` | Erklärungen zum Testdruck: Ablauf (Abschnitt 1), Dateitabelle (2), Spaltenformate (3), **warum der Anfang nicht synchronisiert ist** (4), **was deshalb geschehen ist** (5), Ergebnisse (6), Nachrechnen (7) |

Nicht Teil des Auftrags bzw. ignorieren: `meine_projektarbeit.diff` und `meine_projektarbeit_utf8.diff` im Firmware-Klon (veraltete Snapshots); der FWLOG-G-Code-Viewer (`fwlog_viewer`) samt seinen Handoffs — existiert nur lokal beim Nutzer.

---

## 2. Die Kette im Code (HEAD; unverändert seit `26469b627b`) — alles [CODE]

Sensor-Modul, `sensor-module/src/main.cpp` (FW 0.7.1):

1. `read_sensor_raw_adc()` (Z. 121): 16 Einzelmessungen `AnalogIn::read() * 4095`, **jede auf eine ganze 12-bit-Zahl gekürzt**, dann ganzzahlig gemittelt.
2. `convert_raw_adc_to_mm()` (Z. 135): 3 Kalibrierpunkte je Achse (Defaults Z. 87–94: raw 7 / 532 / 1119 ↔ 1,47 / 1,68 / 1,99 mm), stückweise linear, roh und im Ergebnis auf den kalibrierten Bereich begrenzt. Kalibrierung nur im RAM (`calibration()` Z. 215).
3. Hauptschleife alle 2 ms (Z. 446–454): `build_payload()` (Z. 293) in den Puffer, `memcpy` mit `__disable_irq()`.
4. Payload 12 Byte: 5 Ziffern ×10000 je Achse (`format_sensor_data_fixed` Z. 268), Versionsbyte 0x01, CRC8 poly 0x07 (`crc8` Z. 280).
5. I2C-Slave `i2c_slave_thread()` (Z. 316): Adresse 0x42 (7-bit) / 0x84, 400 kHz.

Drucker, `lib/Marlin/Marlin/src/`:

6. **Auslöser:** ISR-Zustand `Measure_FILWIDTH` → `filwidth.schedule_update()` (`module/temperature.cpp:3955`) setzt nur ein Flag. `service_update()` (`feature/filwidth.cpp:432`) läuft aus der Temperaturschleife (`temperature.cpp:2348`, einmal je 164-ms-Zyklus, `temperature.cpp:3840`): erst `flush_log()` (Z. 436–437), dann der Poll, wenn Flag gesetzt und 250-ms-Gate offen (Z. 440–445).
7. **Lesen:** `update_from_sensor()` (Z. 457): `i2c::Receive` 12 Byte (Z. 467), Version + CRC (Z. 479–483), `decode_sensor_payload` (Z. 231), Margin-Gate nominal ± 0,6 mm (Z. 500), RX-Echo alle 5 s (Z. 515), Einordnung, wenn das 1-mm-Raster erreicht ist (Z. 525–529).
8. **Einordnung:** `enqueue_sensor_sample()` (Z. 546): `target = filament_position_mm + offset` (Z. 553). Offsets 140,0 / 213,8 mm (`filwidth.h:50/56`, `include/marlin/Configuration_MK4_adv.h:2117/2119`).
9. **Position:** `advance_e()` (Z. 634) wird beim **Planen** eines Blocks aufgerufen (`module/planner.cpp:1785`, in `_populate_block`). Rückzug-Schuld; `filament_position_mm += forward_e_move` (Z. 647, `float`); danach `process_ready_samples()` (Z. 593), Pop wenn `filament_position_mm >= Ziel` (Z. 578).
10. **Lookahead:** `_populate_block` (`planner.cpp:1432–1443`): `e_raw = |de · mm_per_mstep|`; `get_averaged_size_ratio(e_raw · e_factor)` (Z. 653), Clamp ±20 % (Z. 714); zweimal mit `apply_filament_width_sensor` (Z. 949) dazwischen (seit 10114, Abschnitt 3.1).
11. **Umsetzung:** `e_msteps_float = de · e_factor` (Z. 1447), `e_msteps = |…| + 0,5` (Z. 1448), `delta_mm.e` (Z. 1494), Log-Capture (Z. 1457).
12. G-code `gcode/feature/filwidth/M404-M407.cpp`: M404 (36), M405 (48, beendet Logging Z. 58), M406 (68, setzt Multiplikator zurück Z. 75), M407 (87). Print-Ende-Hook `src/common/marlin_server.cpp:821`.
13. Konfiguration: `Configuration_MK4_adv.h:2113–2135` (`BLOCK_BUFFER_SIZE` 32 in Z. 1217).

FWLOG-Format: Firmware 10105 (Testdruck) 9 Spalten `time_ms,x,y,e_factor,msteps_raw,msteps_corr,axis_a,axis_b,ellipse_area` (`msteps_corr` ohne Vorzeichen). Ab 10113: 13 Spalten (+ `z_mm, block_seq, cum_e_mm, flags`), `msteps_corr` signiert. **`cum_e_mm` zählt die angeforderte G-code-Länge** (`de · mm_per_mstep`, vorzeichenbehaftet, `filwidth.cpp:87`, float32) — nicht die geförderte Länge und nicht die Planer-Position; für Positionsanalysen weiterhin `msteps_corr` verwenden.

---

## 3. Was heute (2026-12-03) geändert wurde

| Commit | Inhalt | Art |
|---|---|---|
| `3ab15cf6fd` | planner.cpp: Lookahead über die geförderte Blocklänge, zwei Schritte; pipeline_test T20 | **Firmware** (Binärstand = Build 10114) |
| `67cc39cd5e` | Auswertungsskripte vom 17.11. (`auswertung.py`, `fehler_roh.py`) ins Repo | nur Skripte |
| `26469b627b` | Analyseskripte von heute (`scripts/print_analysis/`, 10 Dateien + README) ins Repo | nur Skripte |
| *(Titel `testprint_data: archive …`)* | `d5ad77e014`: `testprint_data/` — Testdruckdaten, Ergebnisse, README mit Erklärungen, Snapshots von `AGENTS.md`, diesem Handoff und dem Runbook | nur Daten/Dokumentation |
| *(Titel `testprint_data: refresh the handoff snapshot`)* | nur `testprint_data/docs/HANDOFF_KETTENREVIEW.md` (diese Datei) und zwei berichtigte Angaben in `testprint_data/README.md` (Zahl der Graphen; Rohlog gegen CSV) | nur Dokumentation |
| *(Titel `testprint_data: handoff for an off-machine review`)* | nur `testprint_data/`: Diff-Dateien als Kopie nach `docs/`, Hinweise darauf in `AGENTS.md` und `README.md`, dieses Handoff auf „Klon auf einer Remote-Maschine“ umgestellt (vorher: lokale Windows-Pfade) | nur Dokumentation |
| *(Titel `testprint_data: note the hash abbreviations in the handoff`)* | ein Satz im Handoff (Abschnitt 1): im frischen Klon sind die Abkürzungen in den `index`-Zeilen des Diffs kürzer als in der Kopie | nur Dokumentation |

Alle sind gepusht; seit `3ab15cf6fd` enthält HEAD keine Firmware-Änderung mehr.

### 3.1 Firmware: Zwei-Schritt-Integration im Lookahead — Commit `3ab15cf6fd`, Build 6.3.3-SENS1+10114

**Befund:** Die Queues sind in gefördertem Filament indiziert (`delta_mm.e = de · e_factor · mm_per_mstep`), das Lookahead-Integral lief aber über die angeforderte G-code-Länge. Bei Faktor 1,09 fehlten die letzten 9 % jedes Blocks im Mittel. Der Fehler entsteht nur, wo sich der Durchmesser innerhalb des Blocks ändert.

**Simulation [DATA]** (`scripts/print_analysis/lookahead_sim.py`, Firmware-Logik nachgebaut), Volumenfehler je Block:

| | bisheriger Code (`ist`) | 1 Schritt (`fix`) | 2 Schritte (`it2`) |
|---|---|---|---|
| echte Blockfolge, Mittel | 0,0019 % | 0,0001 % | 0,0000 % |
| echte Blockfolge, P99 | 0,058 % | 0,002 % | 0,000 % |
| echte Blockfolge, Max | 0,276 % | 0,241 % | 0,014 % |
| Blöcke > 0,05 % / > 0,10 % | 163 / 30 | 1 / 1 | 0 / 0 |
| künstliches Filament (dünn, Faktor ≈ 1,09), 1-mm-Blöcke, Mittel / Max | 0,105 / 0,517 % | 0,035 / 0,157 % | 0,001 / 0,006 % |
| dito, 5-mm-Blöcke, Mittel / Max | 0,389 / 0,916 % | 0,192 / 0,497 % | 0,011 / 0,040 % |

Ein Schritt allein (Faktor des vorigen Blocks) ist bei langen Blöcken schlechter als der alte Code (5 mm, nominelles Filament: 0,129 % statt 0,093 %). Deshalb zwei Schritte.

**Änderung** (`planner.cpp:1432–1443`):

```cpp
if (filwidth.enabled && de) {
    const float e_raw = ABS(de * mm_per_mstep[E_AXIS_N(extruder)]);
    float size_ratio = filwidth.get_averaged_size_ratio(e_raw * e_factor[extruder]);
    if (FilamentWidthSensor::correction_enabled) {
        planner.apply_filament_width_sensor(size_ratio);
        size_ratio = filwidth.get_averaged_size_ratio(e_raw * e_factor[extruder]);
        planner.apply_filament_width_sensor(size_ratio);
    }
}
```

Bei ausgeschalteter Korrektur (M406) ist `e_factor` der normale Flussfaktor, der eine Schritt deckt dann exakt die geförderte Länge; auch das geloggte `ellipse_area` wird dadurch exakt.

**Test:** `scripts/pipeline_test.py` **T20** neu (7 Checks, Gesamt 60/60): Block mit Querschnittssprung: Volumenfehler alt −0,514 %, zwei Schritte −0,064 %, Fixpunkt (8 Schritte) −0,000 %; Faktor alt 1,04131 → neu 1,04670 (Fixpunkt 1,04746). Zusätzlich: M406-Fall und „konstantes Filament: alt == neu".

**Build:** FLASH 71,17 %, RAM 64,59 %, CCM 76,10 %. Nicht geflasht, nicht auf Hardware erprobt.

### 3.2 Analyseskripte ins Repo — Commits `67cc39cd5e` und `26469b627b`

Die Auswertungs- und Analyseskripte lagen nur im git-ignorierten Datenordner. Sie liegen jetzt in `Prusa-Firmware-Buddy/scripts/print_analysis/` (mit `README.md`) und werden **aus dem Datenordner heraus** aufgerufen (Pfade relativ zum Arbeitsverzeichnis), z. B.
Aufruf aus dem Klon heraus, ohne das Archiv zu verändern: `cp -r Prusa-Firmware-Buddy/testprint_data/testdruck1 /tmp/testdruck1 && cd /tmp/testdruck1 && python <Klon>/scripts/print_analysis/sensor2_bootstrap.py`.
Alle Skripte wurden heute aus dem neuen Ort ausgeführt (bis auf `auswertung.py`/`fehler_roh.py`, die ihre Ausgabedateien überschreiben würden: nur kompiliert). Am Datenordner liegt `SCRIPTS_MOVED.txt` als Hinweis. Durch diese zwei Commits ändert sich die Firmware nicht (Binärstand = `3ab15cf6fd` = 10114).

### 3.3 Dokumentation

`AGENTS.md`: Steps 3 und 5 (Planer-Koordinate, Zwei-Schritt), Abfragetakt, Delay-Zahlen, Skript-Pfade, Zeilennummern im planner.cpp (1447/1448/1494/1785), Segmenter v1.3.1 / 71 Checks, Log-Größe 280 × 52 B, Hinweis auf die veraltete `pipeline_test.py` im Root. Diff-Dateien neu erzeugt.

### 3.4 Analysen ohne Codeänderung

Delay-Messung mit Eichung der Schätzer (Abschnitt 6), Planer-Vorlauf, float32-Drift, Abfragetakt (Abschnitt 4). Beim Prüfen behobene eigene Fehler: (a) Position als vorzeichenbehaftete Summe → bei Rückzügen rückwärts; jetzt `firmware_pos()` (monoton, mit Rückzug-Schuld); (b) die frühere Aussage „Sensor 2 weicht 1,7 mm vom Code ab" war ein Artefakt des Schätzers. (c) die frühere Notiz „das zwischen den Testdruck-Versuchen gesendete M405 wurde verschluckt" ist nicht belegbar und bedeutungslos: `M405` setzt den Positionszähler und die Queues nicht zurück (`filwidth.h:206–210`, auch im geflashten Stand 10105), das tut nur `init()` beim Booten (`filwidth.cpp:335–350`).

---

## 4. Offene Befunde (nicht geändert) mit Begründung

### A. Planer-Vorlauf: die Korrektur greift physisch Q mm zu spät — wichtigster offener Punkt

**Befund [CODE]:** `filament_position_mm` ist eine **Planer-Koordinate**: sie wird beim Planen eines Blocks weitergestellt (`planner.cpp:1785` in `_populate_block`), nicht bei der Ausführung. Der Planer hält seine Schlange gefüllt: `get_next_free_block()` wartet nur, wenn sie voll ist (`planner.h:628–631`), bei `BLOCK_BUFFER_SIZE` 32 also bis zu 31 Blöcke geplant und noch nicht ausgeführt; der G-code-Nachschub (`media_print_loop()`, `marlin_server.cpp:1401`) hält die Befehlsschlange gefüllt.

**Schluss:** Zur Zeit der Abfrage ist die Planungsposition um Q = E-Menge der Schlange vor dem tatsächlich geförderten Filament. Eine Probe gehört damit zu Filament, das Q mm **hinter** dem Querschnitt liegt, der gerade am Sensor ist. Die Korrektur für ein Filamentstück greift Q mm zu spät; physisch wirksamer Abstand = eingestellter Offset + Q.

**Größe [MODELL]** (`scripts/print_analysis/backlog_effekt.py`): Q = rollierende Summe der geförderten Länge (vorzeichenbehaftet, Rückzüge negativ) über 31 Zeilen des Testdrucks — Median 3,17 mm, Mittel 3,17 mm, P5–P95 2,23–4,09 mm, Max 4,73 mm → wirksam ≈ 143,2 / 217,0 mm statt 140,0 / 213,8 mm. Q wächst mit der Blocklänge (31 × Block-E): langen Bahnen ohne Segmentierung entsprechend mehr. **Das ist eine Obergrenze für eine volle Schlange aus E-Blöcken:** Travel-Blöcke (E = 0) belegen Plätze ohne E, der teilweise ausgeführte Block ist nicht abgezogen, und die tatsächliche Schlangenbelegung wurde nicht gemessen.

**Folge [MODELL]:** Verschiebt man die Zuordnung im Log um Q, steigt der Restfehler (längengewichtet, ohne Klemm-Blöcke) von 0,30 % (firmware-intern; je Block sind es die 0,26 % der Auswertung) auf 0,88 %; konstante Verschiebung 1 / 2 / 3 / 5 / 8 / 12 mm → 0,51 / 0,70 / 0,82 / 1,05 / 1,30 / 1,52 %.

**Warum unsichtbar:** Das Log ist in Planer-Koordinaten in sich stimmig; das Modell in `pipeline_test.py` hat keinen Planer-Vorlauf (1-mm-Schritt, sofortige Zuordnung) — derselbe Grund, warum die Tests auch den ersten Sync-Fehler nicht sahen.

**Fix-Richtung (nicht entworfen, Hinweise ungeprüft):** Probe der tatsächlich geförderten Menge zuordnen (Ziel = ausgeführte E-Position + Offset; vermutlich Planungsposition minus E der Schlange, `block_t.steps`, oder ein Haken in `Planner::discard_current_block()` `planner.h:935`; `stepper.count_position[E_AXIS]` wird in `module/stepper.cpp:1474` gepflegt — Bedeutung bei aktivem LIN_ADVANCE prüfen). Pop und Integral bleiben gegen die Planungsposition. Nebenstellen, an denen `next_enqueue_mm = filament_position_mm` gesetzt wird: `set_delay_cm()` (Z. 356, von M405 aufgerufen) und `trip_watchdog()` (Z. 400); dazu Raster, Kaltstart, Watchdog. Für den Nachweis im nächsten Log die ausgeführte Position mitloggen.

### B. float32-Drift des Positions-Zählers

**Befund [CODE]:** `filament_position_mm` ist `float`, wird nur in `init()` auf 0 gesetzt (`filwidth.cpp:339`) und wächst mit jedem Vorwärts-Block (Z. 647). Zuwächse unter einem halben float32-ulp werden weggerundet, sobald der Zähler groß ist.

**Größe [DATA]** (`scripts/print_analysis/float32_drift.py`, Blockfolge des Testdrucks = 1,87 m, Startposition variiert): Abweichung nach einem Druck −0,01 mm (Start 0), −0,08 mm (1 m), −0,25 mm (2 m), +0,003 mm (4 m), −0,55 mm (8 m), +0,55 mm (16 m), +1,38 mm (32 m), +2,47 mm (100 m), −29,6 mm (335 m ≈ 1 kg Filament seit dem Einschalten).

**Einordnung:** Für den Testdruck vernachlässigbar (nur wenige Meter seit dem Booten — die tatsächliche Startposition ist nicht geloggt). Für lange Drucke ohne Stromzyklus ein echter Fehler. Die Zielpositionen und das Lookahead-Fenster sind ebenfalls float32.

**Fix-Richtung:** Akkumulieren in `double` oder ganzzahligen Msteps, oder Nullung beim Druckstart.

### C. Abfragetakt: effektiv 328 ms statt 250 ms

**[CODE]** Das 250-ms-Gate wird nur in `service_update()` geprüft, das einmal je 164-ms-Temperaturzyklus läuft (`temperature.cpp:3840`) → Poll jedes zweite Mal = 328 ms. **[DATA]** Echo-Abstand Median 5,283 s (5,17–5,395 s) = 16 Polls × 330 ms (`scripts/print_analysis/delay_takt.py`). Folge: ≈ 0,57 mm Filament je Abfrage bei 1,73 mm/s, Probenabstand 1,0–1,7 mm. Nur Ungenauigkeit/Dokumentation, kein Fehler — `AGENTS.md` ist korrigiert.

### D. Die Restfehler-Angabe des Papers ist firmware-intern

Die 0,26 % (Abschnitt 5) vergleichen die angewandte Korrektur mit der Düsenfläche, die die **Firmware selbst** annimmt. Physisch kommt Befund A dazu: schätzungsweise ≈ 0,9 %, also ≈ 89 % Fehlerreduktion statt 97 %. Die 8,53 % ohne Korrektur sind davon nicht betroffen (reine Statistik des Filaments). **Das ist zu entscheiden, bevor die Zahl ins Paper geht.**

### E. Nur notiert, nicht analysiert — Kandidaten für die Prüfung

1. **Sensorseitiges Clamping gegen das Margin-Gate [CODE]:** Werte außerhalb des kalibrierten Bereichs werden auf 1,47–1,99 mm begrenzt. Das Margin-Gate (1,15–2,35 mm) lässt sie durch; das Protokoll hat kein Gültigkeits-Flag. Filamentende sieht damit wie ein gültiger Messwert aus.
2. **ADC-Auflösung [CODE]:** Jede der 16 Einzelmessungen wird vor der Mittelung auf ganze 12 bit gekürzt → kein Zugewinn unter einem ADC-Count (≈ 0,40–0,53 µm nach der Standard-Kalibrierung). Grenze, kein Fehler.
3. **Standard-Kalibrierung [CODE]:** nichtlinear (0,40 vs. 0,53 µm/Count), `raw 7 ↔ 1,47 mm` ist auffällig; im Testdruck wurde sie unverändert genutzt („nur relativ verlässlich").
4. **`cum_e_mm` [CODE]:** zählt angeforderte G-code-Länge, float32 → keine Positionskoordinate; driftet bei langen Sitzungen.
5. **RX-Echo-Zeile:** trägt weder Position noch Zeitstempel; die Delay-Messung hängt an der Position im Datenstrom (für diesen Druck als exakt nachgewiesen, konstruktiv aber empfindlich).
6. **`get_averaged_size_ratio()` Z. 692:** `if (step_length <= 0.0f) step_length = 0.0001f;` — bei großen Positionen (float32-Auflösung) können Zielpositionen zusammenfallen; prüfen, ob der Ersatz den Mittelwert verzerren kann.
7. **Segmentierung:** `scripts/segment_gcode.py` teilt auf ≤ 25 mm Bahn (≈ 0,9 mm Filament je Block bei 0,42 × 0,2 mm) → Q bis ≈ 27 mm (Befund A). Im Testdruck waren die Blöcke kurz (Median 0,158 mm gefördert), deshalb nur wenige Millimeter (Median 3,2 mm, Abschnitt A).
8. **Sensor-Modul-Dokumentation** (`TECHNISCHE_DOKUMENTATION_SENSOR_MODULE.md`): geschrieben für FW 0.6.0 / 10-Byte-Payload, vor Versionsbyte + CRC.
9. **Kein Reset der räumlichen Zuordnung per G-code [CODE]:** Nach ungetrackter Filamentbewegung (von Hand durch den Sensor) bleibt die Zuordnung bis zum Neustart verschoben; `M405` setzt Position und Queues nicht zurück (Abschnitt 3.4 c). Im Testdruck nicht ursächlich — der Zähler war nur vom Laden vorbefüllt —, aber das 214-mm-„Unsicherheitsband" der Auswertung beruht auf genau diesem Risiko.

---

## 5. Testdruck 2026-11-16 — Zahlen, die das Paper verwendet

Quelle: `testprint_data/Messergebnisse_Testdruck1/ZUSAMMENFASSUNG_TESTDRUCK1.md` und `AUSWERTUNG_TESTDRUCK1.md` (Auswertung vom 2026-11-17, heute **nicht** neu gerechnet, nur eingelesen).

**Ablauf und Sync-Geschichte des Drucks** (zwei Versuche, vom Laden vorbefüllter Zähler, Achse B bis Zeile 408 auf 1,75 mm, noch laufendes Logging aus Versuch 1, 214-mm-Band; was in Firmware, Tests und Auswertung deshalb geändert wurde): `Prusa-Firmware-Buddy/testprint_data/README.md`, Abschnitte 4 und 5. Die dortigen Zeilen- und Zeitangaben sind heute aus den Daten nachgerechnet.

- Firmware 6.3.3-SENS1+10105, Sensor-Modul FW 0.7.0 mit Standard-Kalibrierung. Modus A (Korrektur an + Voll-Logging): 18.140 Blöcke, 20,1 min, 0 Drops. Probekörper: 2 × (Langbox, Kamm, 4 Pins), 10 mm hoch.
- Bereinigung: Purge 12 + Warm-up 396 + Unsicherheitsband 2.498 Zeilen entfernt → 15.234 Zeilen ab Zeile 2906 „streng gültig". **Davon sind 874 Rückzugs-Blöcke**; die Statistik läuft über 14.360 Extrusionsblöcke (`msteps_raw > 0`) = Zeilen der `testdruck1_kurz_clean.csv` (14.360 + Kopfzeile, identisch in beiden Ablageorten).
- Filament: Achse A 1,5801 ± 0,0010 mm [1,470–1,730], Achse B 1,7709 ± 0,0006 mm [1,670–1,840], Ovalität 0,191 mm (max 0,290), Ersatzdurchmesser 1,6726 mm (−4,4 %).
- Kein Richtungseffekt: rechts−links = −2,1 ± 5,5 µm (A), −0,3 ± 3,0 µm (B).
- 98,1 % der Blöcke korrigiert; e_factor 1,0963 ± 0,0010 [0,980–1,200]; 536 Blöcke (3,7 %) am +20-%-Clamp.
- Volumetrischer Fehler 8,53 % → 0,26 % im Mittel (97 %), Max 23,09 % → 7,70 %. Ohne Klemm-Blöcke: Rest max 0,652 %, Mittel 0,247 % (1 Mstep ≈ 0,66 µm).
- Regelgesetz-Validierung über 14.087 ungesättigte Blöcke: Residuum −0,03 ± 0,05 µm.

**Zu berichtigen:** Die Restfehler-Angabe ist firmware-intern (Befund D). Alle übrigen Zahlen beschreiben das Firmware-Verhalten und bleiben gültig.

Datendateien: `testprint_data/testdruck1/` (Datei für Datei in Abschnitt 1; Spaltenformate in Abschnitt 2 und in `testprint_data/README.md`, Abschnitt 3). Im Rohlog trägt jede Zeile das Präfix `FWLOG,` (= 10 Kommafelder). Geförderte Länge des Drucks (Planer-Position, monoton): 1875,2 mm.

---

## 6. Delay-Messung aus den Daten — was gilt und was nicht mehr

Methode: Live-Sensorwert (RX-Echo, alle 5 s, Position im Datenstrom zwischen zwei FWLOG-Zeilen) gegen den Düsenwert (FWLOG `axis_a/b`) entlang der Filamentlänge, alles in Planer-Koordinaten. Skripte `delayanalyse.py`, `sensor2_*.py`.

| Größe | Code | Gemessen (exakter Wertvergleich, Bootstrap) |
|---|---|---|
| Sensor 1 → Achse A | 140,0 mm | **141,13 mm** (95 %: 140,7–141,4) |
| Sensor 2 → Achse B | 213,8 mm | **214,75 mm** (214,4–215,4) |
| Abstand Sensor 2 − Sensor 1 | 73,8 mm | **73,62 mm** (73,1–74,2) |

- Der Abstand beider Achsen ist **bestätigt**. Die Firmware wendet 140,0 / 213,8 mm an (Planer-Koordinaten).
- Die gemeinsame Verschiebung von ≈ +1,0 mm ist eine Eigenschaft des Messverfahrens: Die Düsenwerte sind Stichproben (1 mm / 328 ms); eine Durchmesseränderung erscheint darin im Mittel später als im Live-Signal. Nachgebildete Messkette (`sensor2_rastermodell.py`): +0,78 bis +0,84 mm. Die Zeit-Zuordnung der Sensorzeilen ist exakt (nie mehr als 34 Zeilen im Ausgabepuffer, 48 wären nötig, um eine Zeile zu verspäten).
- Der Kreuzkorrelations-Schätzer (`delayanalyse.py`) liefert 139,78 / 215,31 mm und ist **kurvenform- und phasenabhängig**: Eichung mit künstlichen Signalen bekannter Verschiebung → Abweichung −1,7 bis +0,5 mm, während der exakte Vergleich den wahren Wert auf ≤ 0,2 mm trifft. **Nicht mehr zitieren:** „Sensor 2 → B = 215,5 mm, 1,7 mm neben dem Code".
- Die physisch wirksamen Abstände stehen in Befund A (nicht messbar aus diesem Log; mit ihm auch die mechanischen Abstände von 140 / 73,8 mm nicht prüfen).

---

## 7. Lookahead-Fenster

Erledigt in 10114 (Abschnitt 3.1). Offen nur: auf Hardware bestätigen, sobald der Nutzer flasht.

---

## 8. Was wo liegt

**Im Klon — alles, was die Prüfung braucht:** Quellcode und Tests beider Repos, `Prusa-Firmware-Buddy/scripts/print_analysis/` und der Ordner `Prusa-Firmware-Buddy/testprint_data/` mit den Testdruckdaten, Ergebnissen, Erklärungen und den Doks unter `docs/` (Abschnitt 1).

**Nur beim Nutzer lokal, für die Prüfung nicht nötig:** der ursprüngliche Arbeitsbereich (Originale von `AGENTS.md`, diesem Handoff und den Diff-Dateien — in `testprint_data/docs/` liegen byteidentische Kopien), die git-ignorierte Arbeitskopie der Daten (`testprint_sessions/`, Ablageort neuer Mitschnitte), `build/products/` (Binärdateien 10112, 10113, 10114), `fwlog_viewer/` (lokales Repo ohne Remote), `crash_dumps/`, `cheatsheet/`.

GitHub-Push: braucht Zugangsdaten. Fehlen sie: den Nutzer informieren, Ergebnisse als Patch oder Vorschlag ausgeben — nicht wiederholt versuchen.

---

## 9. Nicht geprüft / Lücken

- Firmware-Stand auf Drucker (10105) und Sensor-Modul (0.7.0 geflasht): Aufzeichnung, heute keine Serienverbindung.
- Build 10114: nicht geflasht, kein Lauf auf Hardware; nur die Variante `--bootloader no` gebaut.
- Sensor-Modul: native Unit-Tests (`pio test -e native_test`, 16 Tests in `test/test_main.cpp`) sind auf dem Rechner des Nutzers nicht ausführbar (kein gcc); letzter bekannter Stand 16/16 vom 2026-11-16 [NOTIZ]. Auf der Remote-Maschine mit PlatformIO und C++-Compiler ausführbar. Firmware 0.7.1 ist committet, auf dem Modul läuft laut Aufzeichnung 0.7.0.
- Planer-Vorlauf: Schlangenbelegung nicht gemessen (Annahme „voll" aus dem Code); Q und die 0,9 % sind Schätzungen; Fix nicht entworfen.
- Die Auswertung vom 2026-11-17 wurde heute nicht neu gerechnet (würde Ausgaben überschreiben); nur eingelesen, Zeilenzahl-Differenz 15.234 / 14.360 geklärt.
- Physikalische Abstände Sensor → Schmelzweg und Sensor ↔ Sensor sind aus dem Log nicht prüfbar.
- FWLOG-Erweiterung 10113 (`z_mm, block_seq, cum_e_mm, flags`, M407 T1) und der Viewer wurden heute nicht reviewt.
- Technische Dokumentation des Sensor-Moduls ist veraltet (FW 0.6.0).

---

## 10. Arbeitsregeln des Nutzers

- Antwort genau auf die gestellte Frage, ohne zusätzliche Themen.
- Flashen macht **nur der Nutzer** (USB-Stick). Kopieren auf den USB-Stick nur nach Rückfrage.
- Firmware-Änderungen: erst Vorschlag mit Begründung, Umsetzung nach Freigabe (Satz im Prompt oben bei Bedarf streichen).
- Commits auf Englisch mit Beschreibung, danach pushen.
- Keine I2C-Transaktion im ISR-Kontext (ISR setzt nur das Flag).
- Der `FILWIDTH_PIN`-Platzhalter in `pins_BUDDY_2209_02.h` muss bleiben (Marlin `SanityCheck.h`).
- UI/HANDOFF-Texte: keine Elemente, die nicht verlangt wurden (der Nutzer prüft Formulierungen Wort für Wort).

---

## 11. Sofort-Checkliste

```
cd Prusa-Firmware-Buddy
git status && git log --oneline -6                      # sauber
python scripts/pipeline_test.py                         # 60/60
python scripts/test_segment_gcode.py                    # 71/71
git diff 77255c9c85 HEAD -- lib/Marlin/Marlin/src/module/planner.cpp | head -80
cat testprint_data/README.md                            # Testdruck: Daten, Sync-Geschichte, was getan wurde

R=$(pwd)
cp -r testprint_data/testdruck1 /tmp/testdruck1 && cd /tmp/testdruck1
python $R/scripts/print_analysis/sensor2_bootstrap.py   # 141,13 / 214,75 / 73,62
python $R/scripts/print_analysis/backlog_effekt.py      # Q 3,17 mm; 0,30 % -> 0,88 %
python $R/scripts/print_analysis/float32_drift.py       # Drift-Tabelle
python $R/scripts/print_analysis/delay_takt.py          # Poll 330 ms, Puffer max 34
python $R/scripts/print_analysis/lookahead_sim.py       # mehrere Minuten
```
