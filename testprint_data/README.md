# testprint_data — Testdruck vom 2026-11-16: Daten, Auswertung, Erklärungen

Sammelordner für die Dauer der Entwicklung: alles, was zum protokollierten Testdruck
`testdruck1_kurz` gehört und kein Quellcode ist. Er ist bewusst abgeschottet und lässt sich
später als Ganzes entfernen (`git rm -r testprint_data`). Die Firmware ändert sich durch
diesen Ordner nicht.

Die Analysescripts liegen im selben Repo unter `scripts/print_analysis/` (mit eigener README).

---

## 1. Der Testdruck

| | |
|---|---|
| Datum | 2026-11-16 |
| Drucker / Firmware | Prusa MK4IS, Firmware 6.3.3-SENS1+10105 |
| Sensor-Modul | FW 0.7.0 mit Standard-Kalibrierung (absolute Werte nur eingeschränkt verlässlich) |
| G-code | `testdruck1/testdruck1_kurz.gcode`: PrusaSlicer 2.9.4, Druckprofil „0.20mm SPEED @MK4IS 0.4", Drucker „Original Prusa MK4 Input Shaper 0.4 nozzle", Filament „Prusament PLA @PGIS", Schicht 0,2 mm |
| Nachbearbeitung | `scripts/segment_gcode.py` v1.3.1: Bahnen ≤ 25 mm, Korrektur während des ganzen Drucks an, Voll-Logging (`M407 L1` vor der ersten Druckbahn, `M407 L0` + `M407 D` am Dateiende) |
| Geschwindigkeiten | Wände 60 mm/s, Infill 120 mm/s |
| Probekörper | 2 × (Langbox 60×8 mm, Kamm 4×40 mm, 4 Pins 5×5 mm), 10 mm hoch, je einmal links und rechts (Richtungstest) |
| Aufzeichnung | Laptop direkt am USB des Druckers, `scripts/fwlog_capture.py` |
| Umfang | 20,1 min Druckzeit, 18.140 FWLOG-Zeilen in der CSV, 0 verworfene Zeilen |
| Versuche | 2. Versuch = dieser Datensatz; der 1. Versuch wurde abgebrochen (`versuch1_abgebrochen/`) |

---

## 2. Dateien

| Pfad | Inhalt |
|---|---|
| `testdruck1/testdruck1_kurz_raw.log` | vollständiger USB-Mitschnitt: 18.169 FWLOG-Zeilen, 240 `FilWidth RX`-Zeilen, Statuszeilen des Druckers. Die CSV enthält die ersten 18.140 davon textidentisch; die letzten 29 fehlen ihr (beim Logging-Stopp ausgegeben). Die ersten 12 Zeilen stehen im Rohlog noch vor der Kopfzeile (Rohlog-Zeile 345), die der Drucker bei `M407 L1` ausgibt |
| `testdruck1/testdruck1_kurz_fwlog.csv` | 18.140 FWLOG-Zeilen, 9 Spalten — Grundlage aller Auswertungen |
| `testdruck1/testdruck1_kurz_clean.csv` | bereinigte Menge: 14.360 Extrusionsblöcke ab Zeile 2906, mit Zone und Fahrtrichtung |
| `testdruck1/testdruck1_kurz.gcode`, `testdruck1/probekoerper-reduced.3mf` | gedruckter G-code (681.389 Bytes, byteidentisch zum Drucklauf) und 3MF-Vorlage |
| `testdruck1/versuch1_abgebrochen/` | Rohlog und CSV des abgebrochenen 1. Versuchs (167 Zeilen) |
| `testdruck1/AUSWERTUNG_TESTDRUCK1.md` | Detailauswertung vom 2026-11-17 |
| `testdruck1/auswertung_*.png` | 10 Graphen der Auswertung (Durchmesser, Korrektur, Regelgesetz, Richtung, Zonen, Microsteps, XY-Karte, Fehler mit und ohne Glättung) |
| `testdruck1/graph_*.png` | 5 Graphen der Erstauswertung vom 2026-11-16 |
| `testdruck1/delay_overlay.png` | Overlay der Delay-Messung vom 2026-12-03 |
| `Messergebnisse_Testdruck1/` | aufgeräumter Ergebnisordner fürs Paper: `ZUSAMMENFASSUNG_TESTDRUCK1.md`, `AUSWERTUNG_TESTDRUCK1.md`, bereinigte CSV, 10 Graphen in `Graphen/` |
| `docs/AGENTS.md` | Snapshot der Projektreferenz vom 2026-12-03 |
| `docs/HANDOFF_KETTENREVIEW.md` | Snapshot der Übergabe an einen Review-Agenten (Kette Sensor → Düse) vom 2026-12-03, mit allen offenen Befunden |
| `docs/RUNBOOK_TESTDRUCK.md` | Ablauf eines protokollierten Testdrucks |
| `docs/firmware_changes_full.diff`, `docs/firmware_changes_full_nowhitespace.diff` | Projekt-Diff ab Gabelpunkt (`77255c9c85`) ohne diesen Ordner, Stand vom 2026-12-03: 41 Dateien. Kopie für einen Klon auf einem anderen Rechner; die `-w`-Fassung ist besser lesbar. Neu erzeugen im Firmware-Repo: `git diff 77255c9c85 HEAD -- . ':!testprint_data'` bzw. mit `-w` |

Die Originale liegen im Workspace (`Firmware_Dev_Paper/`); die Snapshots und Diff-Kopien in
`docs/` sind Momentaufnahmen. Der Arbeitsordner `Prusa-Firmware-Buddy/testprint_sessions/testdruck1/`
(git-ignoriert) enthält dieselben Daten von Versuch 2; er bleibt der Ablageort für neue Mitschnitte.

---

## 3. Datenformat

- **FWLOG, Firmware 10105** — eine Zeile je Planer-Block mit E-Bewegung, auch Rückzüge:
  `time_ms, x_mm, y_mm, e_factor, msteps_raw, msteps_corr, axis_a_mm, axis_b_mm, ellipse_area_mm2`.
  `time_ms` ist der Planungszeitpunkt, `x/y` die Block-Zielposition, `msteps_raw` die angeforderte
  Länge in Microsteps (1.520 je mm), `msteps_corr` die ausgeführte. `axis_a/b` sind die zuletzt an
  der Düse „angekommenen" Messwerte, `e_factor` und `ellipse_area` stammen aus dem Lookahead-Integral
  über den Block. `msteps_corr` ist in dieser Firmware **ohne Vorzeichen**.
- Im Rohlog trägt jede Zeile das Präfix `FWLOG,` (10 Kommafelder).
- `echo: FilWidth RX axis_a_mm=… axis_b_mm=… eq_mm=…` — Live-Sensorwert, alle 5 s, ohne Zeitstempel
  und ohne Position.
- **Bereinigte CSV:** `time_ms, x_mm, y_mm, e_factor, msteps_raw, msteps_corr_signed, axis_a_mm,
  axis_b_mm, ellipse_area_mm2, zone, direction`; `msteps_corr_signed` trägt das aus `msteps_raw`
  wiederhergestellte Vorzeichen.

---

## 4. Warum der Anfang nicht synchronisiert ist

**Grundlage:** Die Firmware ordnet jede Messung einer Zielposition zu — Sensor 1 bei +140 mm,
Sensor 2 bei +213,8 mm, gezählt in gefördertem Filament seit dem Einschalten. Erst wenn der
Zähler diese Position erreicht, fließt der Messwert in die Korrektur ein; bis dahin gilt der
Anfangswert 1,75 mm. Der Zähler wird **nicht je Druck** zurückgesetzt, sondern nur beim Booten
(`init()`, `filwidth.cpp:335–350`).

Ablauf, belegt durch die Daten:

1. **Versuch 1 (t ≈ 726–739 s):** Kaltstart wie erwartet — alle 167 Zeilen 1,75/1,75 mm,
   `e_factor` 1,00. Der Zähler hatte 140 mm noch nicht erreicht. Der Nutzer brach ab, weil das
   Filament nicht richtig geladen war, und lud es nach.
2. **Laden zwischen den Versuchen:** Die Extruderbewegungen beim Laden führten den Zähler über
   140 mm, aber nicht über 213,8 mm.
3. **Versuch 2 ab t ≈ 952 s:**
   - Achse A liefert ab der ersten Zeile Messwerte (1,66 mm; in den Zeilen 0–407 nie 1,75).
   - Achse B steht bis Zeile 407 auf dem Anfangswert 1,75 mm; erster Messwert in Zeile 408
     (t = 1112,0 s: 1,75 → 1,65 mm).
   - Folge: In den ersten 396 Druckzeilen rechnet die Korrektur mit einer gemessenen A-Achse und
     einer nominellen B-Achse — „nur teilweise synchronisiert" (Warm-up-Phase).
4. **Das Logging lief noch aus Versuch 1.** Der abgebrochene Druck erreichte sein `M407 L0` nie,
   das Logging-Flag blieb eingeschaltet. Deshalb stehen die 12 E-Bewegungen des Start-G-codes von
   Versuch 2 (Rückzug, Purge-Linie, Wischen; alle bei y = −4) **vor** der CSV-Kopfzeile im Rohlog
   und vor `M407 L1` im G-code (Zeile 252).
5. **Unsicherheitsband — Vorsicht, kein nachgewiesener Fehler.** Die nächsten 214 mm Filament nach
   dem B-Übergang (Zeilen bis 2905) stammen aus Proben, die noch vor dem Hand-Load zwischen den
   Versuchen aufgenommen wurden. Wäre das Filament dabei von Hand durch den Sensor bewegt worden —
   vom Extruder unbemerkt —, wären diese Proben räumlich verschoben. Das lässt sich aus dem Log
   weder belegen noch ausschließen, deshalb hat die Auswertung diesen Bereich entfernt.
   214 mm ist der Offset von Sensor 2, also der längste Weg, den eine damals bereits in der
   Schlange stehende Probe noch zurücklegen kann.
6. **Ab Zeile 2906** (t = 173,8 s Druckzeit, ≈ 467 mm Filament) stammen alle verwendeten Proben aus
   Versuch 2 — streng gültig.

**Korrektur einer früheren Annahme.** Zwischen den Versuchen wurde `M405` gesendet, um die
Zuordnung zurückzusetzen; die damalige Notiz lautete, der Befehl sei im Zustand „busy: processing"
verschluckt worden. Das ist aus den Daten nicht belegbar — und es wäre wirkungslos gewesen:
`M405` ruft `enable(true)` (`filwidth.h:206–210`, unverändert seit Commit `ef83ccf884`, auch im
geflashten Stand 10105), und das setzt nur den Poll-Status, `enabled` und `correction_enabled`.
Positionszähler und Queues setzt allein `init()` beim Booten auf null. Die Achse-A-Werte ab der
ersten Zeile sind durch den vom Laden vorbefüllten Zähler vollständig erklärt.

---

## 5. Was deshalb geschehen ist

### 5.1 Auswertung (2026-11-17, `scripts/print_analysis/auswertung.py`)

Vier Regeln, an den Daten ausgerichtet:

1. Start-G-code-Zeilen mit `y < 0` entfernen (12 Zeilen).
2. Warm-up bis zum ersten anhaltenden Achse-B-Messwert (B verlässt 1,75 mm für mindestens
   5 Zeilen): 396 Zeilen.
3. Unsicherheitsband: 214 mm Filament nach dem B-Übergang: 2.498 Zeilen.
4. Vorzeichen von `msteps_corr` aus `msteps_raw` wiederherstellen.

Ergebnis: 15.234 Zeilen ab Zeile 2906 sind streng gültig (84 % von 18.140); darin sind 874
Rückzugs-Blöcke. Die Statistiken laufen über die 14.360 Extrusionsblöcke (`msteps_raw > 0`) der
bereinigten CSV. Dazu Bericht, bereinigte CSV und Graphen.

### 5.2 Firmware (2026-11-16 abends)

Commits `0c5f29e0ce` und `118732c652` (Pfadkorrektur für den Build); erstmals im Build 10112,
damit auch in 10113 und 10114. Beim Testdruck lief 10105 — die drei Punkte waren dort noch **nicht** enthalten.

1. **Logging endet mit dem Druck.** `finalize_print()` in `src/common/marlin_server.cpp` ruft
   `FilamentWidthSensor::finish_logging()` — auch bei Abbruch. Ein gestoppter Druck kann das
   Logging nicht mehr in die nächste Sitzung hinüberretten.
2. **`M405` beendet zuerst eine laufende Logging-Sitzung**, bevor es den Sensor aktiviert.
3. **`msteps_corr` wird mit Vorzeichen geloggt** (Rückzüge negativ). Im Testdruck stand für den
   Rückzug von −3040 Microsteps der Wert +3214 in der Spalte.

### 5.3 Tests

- `scripts/pipeline_test.py` **T18** (Commit `f31c60569d`) legt das Kaltstart-Verhalten fest:
  Korrektur 0 % bis zum ersten Messwert an der Düse, Achse A ab etwa 141 mm aus Messwerten, beide
  Achsen ab etwa 215 mm; ein Sprung des aktuellen Sensorwerts ändert die Korrektur nicht sofort;
  die ±20-%-Grenze gilt.
- **T16** (in `0c5f29e0ce`) sichert die vorzeichenbehaftete Rechnung von `msteps_corr`, mit dem
  beobachteten Fall.

### 5.4 Lehren und was offen bleibt

- Seit 10112 beginnt und endet das Logging mit dem Druck. Die 12 Start-Zeilen können so nicht
  mehr entstehen.
- **Es gibt keinen G-Code, der Positionszähler oder Queues zurücksetzt.** Nach einer vom Extruder
  unbemerkten Filamentbewegung (von Hand durch den Sensor) bleibt die räumliche Zuordnung bis zum
  Neustart verschoben. Offen; auch im Review-Handoff (`docs/HANDOFF_KETTENREVIEW.md`, Abschnitt 4 E).
- Die Warm-up-Mischung (Achse A gemessen, Achse B nominell) tritt nur auf, solange der Zähler seit
  dem Booten zwischen 140 mm und 213,8 mm steht. Sind beide Queues einmal gefüllt, kommt sie nicht
  wieder.
- `M405` über die serielle Schnittstelle ist im Zustand „busy: processing" nicht verlässlich — und
  setzt die Zuordnung ohnehin nicht zurück (Abschnitt 4).
- Die Bereinigung (Start-Zeilen, Warm-up, Band) ist nur in der Auswertung umgesetzt, nicht in der
  Firmware.

---

## 6. Ergebnisse (Auswertung vom 2026-11-17)

- Filament: Achse A 1,5801 ± 0,0010 mm [1,470–1,730]; Achse B 1,7709 ± 0,0006 mm [1,670–1,840];
  Ovalität im Mittel 0,191 mm (max 0,290); Ersatzdurchmesser 1,6726 mm (−4,4 % gegen nominal).
- **Kein Richtungseffekt:** rechts − links = −2,1 ± 5,5 µm (A), −0,3 ± 3,0 µm (B).
- 98,1 % der Blöcke korrigiert; `e_factor` 1,0963 ± 0,0010 [0,980–1,200]; 536 Blöcke (3,7 %) an der
  +20-%-Grenze.
- Volumetrischer Fehler: 8,53 % → 0,26 % im Mittel (97 %), Maximum 23,09 % → 7,70 %. Ohne die
  Blöcke an der Grenze: Rest maximal 0,652 %, im Mittel 0,247 % (1 Microstep ≈ 0,66 µm).
- Kleinster Regelungsschritt: 1 Microstep ≈ 0,66 µm Filament.
- Regelgesetz geprüft über 14.087 ungesättigte Blöcke: Abweichung −0,03 ± 0,05 µm.

**Bewertung vom 2026-12-03:** Die 0,26 % vergleichen die Korrektur mit der Düsenfläche, die die
Firmware selbst annimmt. Physisch greift die Korrektur um die Vorlaufmenge des Planers zu spät
(schätzungsweise ≈ 0,9 % Restfehler). Einzelheiten und weitere offene Befunde:
`docs/HANDOFF_KETTENREVIEW.md`, Abschnitte 4 und 5.

---

## 7. Nachrechnen

Die Scripts erwarten das Arbeitsverzeichnis mit den Daten. Damit das Archiv unverändert bleibt,
vorher kopieren:

```
cp -r testprint_data/testdruck1 /tmp/testdruck1 && cd /tmp/testdruck1
python <repo>/scripts/print_analysis/auswertung.py            # Bericht, Graphen, bereinigte CSV (schreibt hierher)
python <repo>/scripts/print_analysis/sensor2_bootstrap.py     # Sensor→Düse-Abstände aus den Daten
python <repo>/scripts/print_analysis/backlog_effekt.py        # Planer-Vorlauf und Restfehler
python <repo>/scripts/print_analysis/float32_drift.py         # Drift des Positions-Zählers
python <repo>/scripts/print_analysis/delay_takt.py            # Abfragetakt, Ausgabepuffer
python <repo>/scripts/print_analysis/lookahead_sim.py         # mehrere Minuten
```

`backlog_effekt.py` liest die bereinigte CSV aus dem Arbeitsverzeichnis — im Archiv vorhanden.

---

## 8. Hinweise

- `.gitattributes` (`* -text`) hält die archivierten Bytes unverändert; die Dateien sind mit denen
  im Arbeitsordner identisch.
- Der G-code enthält im PrusaSlicer-Fuß den lokalen Pfad des Post-Prozessors (Zeile 32895).
- Der 1. Versuch ist nur als Rohlog und CSV archiviert (167 Zeilen, alle 1,75/1,75).
- Entfernen: `git rm -r testprint_data` (die Dateien bleiben in der Git-Historie).
