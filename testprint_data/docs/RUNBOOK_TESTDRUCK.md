# Runbook: Testdruck mit Filament-Sensor-Logging (CAD → Graphen)

Komplette Schrittfolge vom CAD-Modell bis zu den fertigen Graphen für einen
Testdruck mit dem 2-Achsen-Filamentsensor (I2C-Modul) auf dem MK4 mit der
Custom-Firmware **6.3.3-SENS1+10105**.

```
CAD ──> STL/3MF ──> PrusaSlicer (+segment_gcode.py) ──> G-code prüfen
     ──> USB-Stick ──> Drucker                        (Sensor-Modul an I2C)
                          │
Laptop ──USB-Kabel──> fwlog_capture.py (FWLOG-Mitschnitt)
                          │
Druck starten ──> Druck läuft ──> EOF-Flush ──> Capture stoppen
                          │
           fwlog_graph.py ──> 5 PNG-Graphen
```

Beteiligte Dateien (alle im Firmware-Repo `Prusa-Firmware-Buddy/`):

| Datei | Zweck |
|---|---|
| `scripts/segment_gcode.py` | PrusaSlicer-Post-Processor: teilt lange Fahrten + injiziert M407/M406-Logging-G-code |
| `scripts/fwlog_capture.py` | Mitschnitt des FWLOG-Datenstroms über USB-Seriell → CSV |
| `scripts/fwlog_graph.py` | erzeugt aus dem CSV 5 Graphen (PNG) |
| `scripts/test_segment_gcode.py` | Testsuite des Segmentierers (66 Checks) |

---

## Phase 0 — Voraussetzungen (Checkliste)

- [ ] Drucker läuft mit **6.3.3-SENS1+10105** (prüfen: Einstellungen → Drucker-Info, oder `M115` über Seriell)
- [ ] Sensor-Modul (Nucleo) hat Strom (USB-Anschluss irgendeiner Quelle — LED blinkt im Herzschlag)
- [ ] I2C-Kabel gesteckt: Modul PB9/PB8 → Drucker **D8(SDA)/D7(SCL)** + **GND gemeinsam**
- [ ] Sensor im Drucker-Menü **aktiviert**: Menü → Sensor Info → Schalter oben = EIN (Standard nach Boot: EIN)
- [ ] Filament eingefädelt, Bett/Filament wie üblich vorbereitet
- [ ] USB-Stick (FAT32) vorhanden für den G-code
- [ ] Laptop-USB-Port frei (dort, wo sonst der OctoPrint-Pi hängt)
- [ ] Kalibrierung des Sensor-Moduls ist die vom Rig (Standardwerte im Flash;
      optional neu kalibrieren: START-Taste am Modul, 3 Punkte je Achse mit
      1.50/1.75/2.00-mm-Referenzen, NEXT-Taste = Punkt übernehmen)

## Phase 1 — CAD-Modell → STL/3MF

1. Testobjekt wählen oder modellieren. **Geeignet:** Objekte mit langen geraden
   Extrusionswegen, z. B. ein Rechteckblock **100 × 60 × 20 mm** (Perimeter +
   Infill-geraden > 25 mm werden segmentiert → viele Korrekturpunkte).
   Ungünstig: nur winzige Features (kaum lange Blöcke).
2. Als STL oder 3MF exportieren (Einheiten mm).

## Phase 2 — PrusaSlicer: Slicen mit Post-Processing

1. Objekt importieren, normales MK4-Profil, 0.2-mm-Schichten.
2. **Wichtig: KEIN Binär-G-code!** PrusaSlicer 2.9+ exportiert für den MK4
   standardmäßig Binär-G-code (bgcode, Magic `GCDE`) — der Segmentierer
   lehnt das seit v1.3.1 hart ab (früher hätte er die Datei zerstört).
   CLI: `--binary-gcode=0`; GUI: *Preferences → Other → Enable binary G-code*
   ausschalten (betrifft nur den Export, nicht das Drucken).
3. **Wichtig:** keine Bogenfitting-Ausgabe (G2/G3) — der Segmentierer teilt nur
   G0/G1. Alle MK4-Default-Profile stehen auf `arc_fitting = emit_center`!
   CLI: `--arc-fitting=disabled`; GUI: Print Settings → Output → Arc Fitting.
3. Post-Processing-Script eintragen unter
   *Print Settings → Output options → Post-processing scripts*:

   **Modus A — Korrektur AN + Logging des kompletten Drucks (empfohlen für den ersten Testdruck):**
   ```
   "C:\Users\groll1960\AppData\Local\Programs\Python\Python311\python.exe" "C:\Users\groll1960\Workspace\Ipf\Firmware_Dev_Paper\Prusa-Firmware-Buddy\scripts\segment_gcode.py" --max-segment-mm 25 --sensor-lines 1000000 --correction-lines 0
   ```

   **Modus B — nur Logging, Korrektur AUS** (Vergleichsdruck für die Arbeit —
   gleiche Geometrie, zeigt das Rohverhalten ohne Regelung; Zeile 1 wird noch
   korrigiert, danach M406):
   ```
   ... segment_gcode.py --max-segment-mm 25 --sensor-lines 1000000 --correction-lines 1
   ```

   **Modus C — Korrektur AN, kein Logging:** `... --sensor-lines 0`
   **Modus D — Kurztest:** Defaults (16 Zeilen loggen, M406 nach 8)

4. *Slice now*. Die PrusaSlicer-Konsole zeigt die Segmentierer-Statistik
   (`[segment_gcode] Moves: ...`), Fehler → Script-Pfad/Python-Pfad prüfen.

## Phase 3 — G-code verifizieren (vor dem Druck!)

G-code-Datei in einen lokalen Ordner legen (z. B. `testprint_sessions/`), dann:

```bash
grep -n "M407\|M406" <datei>.gcode     # M407 L1 vor der 1. Druckzeile, am Dateiende M407 L0 + M407 D (+ ggf. M406)
grep -n "FILWIDTH SEGMENTER" <datei>.gcode  # Statistik-Header vorhanden
grep -c "^G1" <datei>.gcode            # moven-Anzahl plausibel
```

Stichprobe: eine lange Original-Fahrt muss als mehrere kürzere G1-Zeilen
erscheinen (z. B. X0 → X100 als 4 Zeilen à 25 mm wenn genug E je Segment da ist).

## Phase 4 — Auf den USB-Stick kopieren

Stick einstecken (früher Laufwerk `D:`), Inhalt prüfen (nur der G-code soll
drauf), dann kopieren — **vor dem Kopieren bestätigen lassen**.

## Phase 5 — Laptop ↔ Drucker verbinden (statt OctoPrint-Pi)

1. USB-Kabel vom Pi abziehen, in den Laptop stecken.
2. COM-Port finden:
   ```bash
   python scripts/fwlog_capture.py --list
   ```
   → Zeile mit PRUSA/3D-Printer in der Beschreibung, z. B. `COM5`.
3. **Sensor-Vorabcheck** über Seriell (optional, aber empfohlen):
   ```bash
   python scripts/fwlog_capture.py --port COM5 --name precheck --send M115 --send M407
   ```
   → im Raw-Log muss die Firmware-Version und die aktuelle Durchmesserantwort
   stehen; Wert plausibel (±0.1 mm um Ist-Durchmesser)? Sonst Kalibrierung
   wiederholen (Phase 0). Mit Strg+C beenden.

## Phase 6 — Mitschnitt starten

```bash
python scripts/fwlog_capture.py --port COM5 --name testdruck1
```

- schreibt `testprint_sessions/testdruck1_raw.log` (alles) und
  `testprint_sessions/testdruck1_fwlog.csv` (FWLOG-Daten) **fortlaufend**
- Console zeigt alle 100 Einträge einen Fortschritt; `FWLOG,warn,dropped=N`
  wäre ein Warnzeichen (Pufferüberlauf → Phase 9 Troubleshooting)
- **Mitschnitt MUSS laufen, bevor der Druck startet** (sonst gehen Zeilen verloren)

## Phase 7 — Druck starten

Am Drucker: USB-Stick → G-code-Datei → *Drucken*. Der Druck beginnt mit dem
normalen Start-G-code; sobald die erste XY-Extrusionszeile kommt, erscheint im
Mitschnitt die Zeile `FWLOG,time_ms,x_mm,...` (Kopfzeile), danach Datenzeilen.

## Phase 8 — Während des Drucks beobachten

- Einträge-Zähler steigt kontinuierlich (~5–40 Einträge/s je nach Geometrie)
- Keine `dropped`-Warnungen → Puffer reicht (Analyse: 280 Einträge ≈ 10 KB)
- Am Dateiende sendet der G-code automatisch `M407 L0` + `M407 D`;
  die Console meldet `printer stopped logging: FWLOG,logging_stopped,entries=N`

## Phase 9 — Capture stoppen & Graphen bauen

Nach `logging_stopped` (oder Druckende) Strg+C im Capture-Fenster, dann:

```bash
python scripts/fwlog_graph.py testprint_sessions/testdruck1_fwlog.csv
```

→ 5 PNGs neben dem CSV:

| Graph | Zeigt |
|---|---|
| `graph_diameters.png` | Achse 1, Achse 2, Ersatzdurchmesser √(a·b) + Nominal-Linie |
| `graph_correction.png` | angewandter e_factor + Korrektur-% je Block (Regelungsverhalten) |
| `graph_msteps.png` | msteps_raw vs. msteps_corr (Quantisierung der Korrektur) |
| `graph_area.png` | längengewichtete Ellipsenfläche + Nominalfläche |
| `graph_xy_map.png` | Korrektur-% farbcodiert über der Druckfläche (XY-Karte) |

Für die Papier-Arbeit sinnvoll: gleicher Druck einmal in **Modus A** und einmal
in **Modus B** → direkter Vergleich Regler-an/aus.

## Troubleshooting

| Symptom | Ursache / Abhilfe |
|---|---|
| Keine `FWLOG,`-Zeilen im Mitschnitt | Logging nie gestartet — Script nicht im Post-Processor? `M407 L1` im G-code? (`grep -n M407`) |
| `FWLOG,warn,dropped=N` | Printer-Puffer übergelaufen: Host zu langsam/getrennt. N klein (<50) → Daten trotzdem brauchbar; groß → Capture früher starten, USB-Kabel/Laptop-Last prüfen |
| Kein COM-Port | Anderer Port/Treiber; `--list`; Kabel ist Datenkabel? |
| Durchmesser unplausibel (0.5/3.5-Anschläge) | Kalibrierung fällig (Phase 0, letzte Box) oder Sensor falsch positioniert; Margin-Gate hält ±0.6 mm Abweichung automatisch weg |
| e_factor dauerhaft exakt 1.000 | Korrektur aus: `M406` im G-code (Modus B/C) oder Sensor-Schalter im Menü aus |
| PrusaSlicer bricht beim Slicen ab | Python-Pfad falsch, keine Quotes um Pfade mit Leerzeichen |

## Phase 10 — Aufräumen & Archivieren

- `testprint_sessions/<name>_raw.log` + `_fwlog.csv` + PNGs bleiben im Ordner
  (nicht ins Git-Repo — nur die Skripte sind versioniert)
- USB-Stick kann wieder geleert werden
- USB-Kabel zurück an den OctoPrint-Pi, wenn gewünscht

---

## 2. Testdruck (Firmware 10113+) — interaktiver FWLOG-Viewer

Ab Firmware **6.3.3-SENS1+10113** (bbf in `build/products/`, User flasht selbst)
schreibt FWLOG 13 Spalten (`... + z_mm, block_seq, cum_e_mm, flags`) und
`M407 T1` loggt optional auch Fahrten (default AUS — Drain-Analyse in
`fwlog_viewer/DECISIONS.md` D1: nur für kurze/langsame Diagnose-Drücke).

### Phase W0 — Flash + Verifikation

1. `mk4_release_boot_6.3.3-SENS1+10113.bbf` auf USB-Stick → Drucker-Menü
   "Firmware aktualisieren" (wie 10105). Sensor-Modul bleibt, wie es ist.
2. Seriell `M115` → muss `6.3.3-SENS1+10113` melden.
3. `M407` → antwortet weiterhin mit dem aktuellen Durchmesser; `M407 T1` →
   `FWLOG,travels=1` (wieder `M407 T0` zum Ausschalten).

### Phase W1 — Druck + Capture (wie Phasen 2–6)

Gleiche Abläufe wie beim 1. Testdruck (Segmenter injiziert `M407 L1 … L0/D`);
`fwlog_capture.py` erkennt die 13-Spalten-Zeilen automatisch (Header adaptiv).

### Phase W2 — Viewer-Bundle bauen

    cd fwlog_viewer
    python preprocess/make_viewer.py ../Prusa-Firmware-Buddy/testprint_sessions/<name>/<name>_fwlog.csv <pfad>/<print>.gcode -o dist/<name>

- Neue CSVs: `block_seq`/`z_mm` werden direkt genutzt; **Lücken in block_seq
  = Drops** (vorher `FWLOG,warn,dropped=` prüfen).
- Alte 9-Spalten-CSVs (z. B. testdruck1) laufen unverändert weiter
  (Fenster-Matching; 18.140/18.140 Rows validiert).
- Akzeptanz ≥ 99 % gematcht / Median < 0,02 mm wird geprüft (Exit-Code 2 sonst).

### Phase W3 — Auswerten

`dist/<name>/index.html` doppelklicken (offline, kein Server). Sync: beide
Slider, Klick/Drag in beiden Graphen und die Wiedergabe treiben denselben
Cursor (3D-Düse, Karten, Graphen). Warm-up + 214-mm-Band sind schattiert;
"interpoliert" (Travel ohne Logzeile) wird über graue Kartenwerte markiert.
Pipe-Animation (Filament an Düse vs. Sensor): `cum_e − 140` bzw. `− 213.8` mm
— Daten liegen in `viewer_data.json` (`rows.cum`), Visualisierung folgt beim
geplanten Deployment-Umbau.
