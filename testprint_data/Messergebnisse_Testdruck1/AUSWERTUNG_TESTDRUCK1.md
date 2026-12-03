# Auswertung Testdruck `testdruck1_kurz` (16.11.2026)

**Drucker:** Prusa MK4, Firmware 6.3.3-SENS1+10105 · **Sensor-Modul:** FW 0.7.0 (Stock-Kalibrierung)
**Modus A:** Korrektur AN + Voll-Logging · 0.2 mm Schichten · Waende 60 / Infill 120 mm/s
**Geometrie:** 2 × (T1 Langbox 60×8, T3 Kamm 4×40 mm, T4 4 Pins 5×5) · 10 mm hoch

## 1. Datenbereinigung (Sync)

| Bereich | Zeilen | Anteil | Bedeutung |
|---|---|---|---|
| Purge (y<0, vor `M407 L1`) | 12 | 0.1 % | entfernt (Logging lief vom Abbruch her noch) |
| Warm-up (bis Achse-B-Pop, Zeile 408) | 396 | 2.2 % | Achse B = Initialwert 1.75, Korrektur nur teilweise synchronisiert |
| Unsicherheitsband (+214 mm Filament) | 2498 | 13.8 % | Samples von vor dem Hand-Load (rsumlich verschoben) |
| **Streng gueltig** (ab Zeile 2906) | **15234** | **84.0 %** | voll synchronisiert — Basis aller Statistiken |

- Achse-A-Pop: schon im Purge des 2. Versuchs (Lade-Routine hatte ~140 mm getrackt → Pipe vorgefüllt)
- Achse-B-Pop (Warm-up-Ende): Zeile 408, t = 33.0 s, Filament ≈ 60 mm
- Streng gueltig ab: Zeile 2906, t = 173.8 s, Filament ≈ 467 mm
- `msteps_corr`-Vorzeichen von Retractionen wiederhergestellt (Firmware-Fix 10112 ist post-Druck)

## 2. Filamentcharakteristik (streng gueltig)

| Groesse | Mittelwert ± 95%-CI | min | max |
|---|---|---|---|
| Achse A | 1.5801 ± 0.0010 mm | 1.470 | 1.730 |
| Achse B | 1.7709 ± 0.0006 mm | 1.670 | 1.840 |
| Ersatzdurchmesser √(a·b) | 1.6726 mm | 1.590 | 1.755 |
| Ovalitaet \|a−b\| | 0.191 mm | 0.020 | 0.290 |

→ Das Filament ist **real oval** (mittlere Ovalitaet 0.191 mm) und im Mittel 4.4 % duenner als nominal.

## 3. Regelverhalten (streng gueltig)

| Groesse | Wert |
|---|---|
| Bloecke korrigiert (ef ≠ 1.000) | 98.1 % |
| e_factor | 1.0963 ± 0.0010 |
| e_factor Bereich | 0.980 … 1.200 |
| Am Clamp (+20 %) | 536 Bloecke (3.7 %) |
| Korrektur mittel | +9.6 % |

**Regelgesetz-Validierung:** e_factor ≈ A_nom/A_gemessen über 14087 ungesättigte Bloecke: 
Residuum -0.03 µ (±0.05 µ, max 7.6 µ) — die angewandte Korrektur folgt der Ellipsenflaeche wie designed (Rest = Lookahead-Mischung vs. momentaner Pop-Wert).

## 3b. Volumetrischer Fehler: theoretisch vs. Rest nach Korrektur

| Groesse (streng gueltig) | Mittel \|Fehler\| | max \|Fehler\| |
|---|---|---|
| Theoretisch (ohne Korrektur) | 8.53 % | 23.09 % |
| **Rest (mit Korrektur)** | **0.26 %** | **7.70 %** |

→ Die Korrektur reduziert den mittleren volumetrischen Fehler um **97 %** (8.53 % → 0.26 %). Der verbleibende Fehler stammt im Wesentlichen aus den 3.7 % Clamp-Bloecken (erforderliche Korrektur > +20 %) und der mstep-Quantisierung.

## 4. Richtungstest (Kernfrage, streng gueltig)

- **Fahrt →rechts**: n = 3664 · A = 1.5788 ± 0.0020 mm · B = 1.7707 ± 0.0011 mm
- **Fahrt →links**: n = 4221 · A = 1.5809 ± 0.0019 mm · B = 1.7710 ± 0.0010 mm

**Differenz (rechts − links):** Achse A = -2.1 ± 5.5 µm · Achse B = -0.3 ± 3.0 µm
→ nicht signifikant (A) / nicht signifikant (B). Sensorrauschen (σ) liegt bei ~64/35 µm — kein systematischer Richtungssprung nachweisbar.

## 5. Seiten- und Zonenvergleich (streng gueltig)

| Zone | n | Achse A | Achse B | e_factor |
|---|---|---|---|---|
| T1 Box links | 1848 | 1.5836 | 1.7688 | 1.095 |
| T1 Box rechts | 1848 | 1.5800 | 1.7704 | 1.098 |
| T3 Kamm links | 2520 | 1.5850 | 1.7728 | 1.092 |
| T3 Kamm rechts | 2520 | 1.5786 | 1.7738 | 1.095 |
| T4 Pins links | 2792 | 1.5824 | 1.7690 | 1.097 |
| T4 Pins rechts | 2832 | 1.5724 | 1.7704 | 1.102 |

**Seiten-Differenz (rechts − links, Zonemittel):** A = -7 µm · B = +1 µm — im Vergleich zur Streuung zwischen Zonen (4 µm) nicht abgehoben.

## 6. Quantisierung (msteps)

Korrektur-Differenz (msteps_corr − msteps_raw) bei kleinen Bloecken (n = 9882): Verteilung auf ganzzahligen msteps-Stufen, Spanne -1 … 74, Mittel 21.00 → 1 mstep ≈ 0.66 µm Filament pro Stufe (kleinste Korrektur).

## 7. Retractionen

1031 Retraction-/Prime-Bloecke im Druck; nach Vorzeichen-Fix loggen sie korrekt negativ (Beispiel aus den Rohdaten: −3040 → -3214 statt +3214). e_factor verlaeuft ueber die Pin-Zonen (4 Retractionen/Schicht) ohne Sprung — Spatial-Sync bleibt erhalten.

## 8. Grenzen

- Stock-Kalibrierung des Sensor-Moduls: Werte nur relativ verlaesslich (Trend/Regelung ok, Absolutwert mit Vorbehalt).
- Das Unsicherheitsband enthaelt echte Messungen desselben Filaments, nur raeumlich verschoben — die 85+ % Kernstatistik ist davon unberuehrt.
- Achswerte je Zeile = letzter Pop-Wert zur Planungszeit (etwas stehlend gegenueber dem Block-Integral; e_factor ist das exakte Integral).

