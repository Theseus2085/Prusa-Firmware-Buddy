# Zusammenfassung Testdruck 1 — Stichpunkte

## 1. Allgemeines

- Prusa MK4, Firmware 6.3.3-SENS1+10105, Sensor-Modul FW 0.7.0 (Stock-Kalibrierung, nur relativ verlässlich)
- Modus A: Korrektur AN + Voll-Logging; 18.140 Blöcke über 20,1 min, **0 Drops**
- Probekörper: 2 × (Langbox, Kamm, 4 Pins), 10 mm hoch, Wände 60 / Infill 120 mm/s
- Datenbereinigung: Purge (12) + Warm-up bis Achse-B-Sync (396) + Hand-Load-Unsicherheitsband 214 mm (2.498) entfernt → **15.234 Blöcke (84 %) streng gültig**
- Retraktions-Vorzeichen in msteps_corr wiederhergestellt (Firmware-Fix 10112 ab jetzt nativ)

## 2. Kleinster Regelungsschritt & minimaler Restfehler

- Kleinste Korrektur = **1 Microstep ≈ 0,66 µm Filament** (1.520 msteps/mm)
- Relativ pro Block = 1/msteps_raw: z. B. 0,79 % bei 126 msteps (kleinster kritischer Block)
- **Restfehler ohne Clamp-Blöcke: max 0,652 %** — exakt die 1-mstep-Rundung, mehr bleibt nicht
- Restfehler ohne Clamp: Mittel 0,247 %, 99-Perzentil 0,633 %

## 3. Achsen-Ungleichheit (Ovalität)

- Achse A: 1,5801 ± 0,0010 mm [1,470–1,730] · Achse B: 1,7709 ± 0,0006 mm [1,670–1,840]
- Ovalität |a−b|: Mittel 0,191 mm, max 0,290 mm → Filament real oval, Ersatzdurchmesser 1,6726 mm (−4,4 % vs. nominal)
- Achse A trägt die Variation: Zonen-Streuung A ≈ 13 µm vs. B ≈ 5 µm
- **Kein Richtungseffekt:** rechts−links = −2,1 ± 5,5 µm (A) / −0,3 ± 3,0 µm (B) — nicht signifikant bei Sensorrauschen σ = 64/35 µm

## 4. Schwankung über den Druckbereich

- Seiten-Differenz (rechts−links, Zonenmittel): A = −7 µm, B = +1 µm — innerhalb der Zonenstreuung
- Zonen-e_factor: 1,092–1.102 (Pins rechts am höchsten, Kamm links am niedrigsten)
- XY-Korrekturkarte zeigt gleichmäßiges, ortsunabhängiges Regeln; Schwankungen kommen vom Filament, nicht vom Bett/der Position

## 5. Regelgüte

- 98,1 % der Blöcke korrigiert · e_factor 1,0963 ± 0,0010 [0,980–1,200] · 3,7 % am +20 %-Clamp
- **Volumetrischer Fehler: 8,53 % → 0,26 % im Mittel (97 % Reduktion)**; max 23,09 % → 7,70 %
- Max-Fehler 7,70 % nur in Clamp-Blöcken (Achse A bis 1,47 mm dünn ⇒ erforderlich > +20 %) — bewusste Sicherheitsgrenze
- Regelgesetz-Validierung: e_factor = A_nom/A_gem über 14.087 Blöcke, **Residuum −0,03 ± 0,05 µm**

## Dateien in diesem Ordner

| Datei | Inhalt |
|---|---|
| `ZUSAMMENFASSUNG_TESTDRUCK1.md` | dieser Bericht |
| `AUSWERTUNG_TESTDRUCK1.md` | Detailauswertung mit allen Tabellen |
| `testdruck1_kurz_clean.csv` | Messdaten, sync-bereinigt (strenge Menge, Zone + Richtung als Spalten, Retraktionen signiert) |
| `Graphen/auswertung_durchmesser.png` | Durchmesser A/B/√(a·b) mit Warm-up- & Unsicherheitsmarkierung |
| `Graphen/auswertung_korrektur.png` | e_factor + Korrektur-%, Clamp-Linie |
| `Graphen/auswertung_regelgesetz.png` | Sollkurve vs. Blöcke (Regelgesetz-Validierung) |
| `Graphen/auswertung_fehler.png` | Fehler vor/nach Korrektur, Rollmedian |
| `Graphen/auswertung_fehler_roh.png` | dito, nur Rohdaten |
| `Graphen/auswertung_richtung.png` | Boxplots Fahrtrichtung |
| `Graphen/auswertung_zonen.png` | Zonen, Achse A |
| `Graphen/auswertung_zonen_ab.png` | Zonen, beide Achsen |
| `Graphen/auswertung_msteps.png` | raw vs. korrigierte Microsteps (Quantisierung) |
| `Graphen/auswertung_xy_map.png` | Korrektur-% über der Druckfläche |
