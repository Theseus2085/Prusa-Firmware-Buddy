#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
delay_takt.py — Nachpruefung der Messkette anhand der echten Zeitstempel.

1) Takt der Sensor-Abfrage aus den Echo-Abstaenden (Echo kommt an dem Poll,
   der als erster >= 5000 ms nach dem vorigen Echo faellt -> Abstand = k * Poll).
2) Zeilen je Ausgabe-Durchlauf (Temperatur-Schleife, 164 ms): wie oft stehen
   beim Echo noch geplante, aber unausgegebene Zeilen im Puffer (> 48 Zeilen
   pro Durchlauf)?  Solche Zeilen staenden im Mitschnitt NACH der Sensorzeile,
   obwohl sie schon geplant waren -> Sensorzeile waere zu frueh eingeordnet.
"""
import numpy as np
import delayanalyse as D

rows, rx = D.load()
t = rows[:, 0]
pos = D.firmware_pos(rows, "corr")
n_all = np.array([r[0] for r in rx])
n_all = n_all[(n_all > 0) & (n_all < len(rows))]
steady = (t[n_all] - t[n_all - 1] < 1000) & (t[np.minimum(n_all + 1, len(rows) - 1)] - t[n_all - 1] < 1000)
n = n_all[steady]
G = (t[n[1:] - 1] - t[n[:-1] - 1]) / 1000.0
G = G[(G > 4.5) & (G < 6.5)]
print("1) Echo-Abstaende (Druckphasen, n=%d): Median %.3f s, 5..95 %%: %.3f .. %.3f s" % (
    len(G), np.median(G), *np.percentile(G, [5, 95])))
for k in (15, 16, 17):
    print("     -> Poll-Intervall, falls %d Polls pro Echo: %.1f ms" % (k, 1000 * np.median(G) / k))

# 2) Zeilen je 164-ms-Zelle fuer alle Phasen
T = 164.0
best = []
for phi in np.arange(0.0, T, 4.0):
    grid = np.arange(t[0] - phi + T, t[-1] + T, T)
    cnt = np.histogram(t, bins=np.concatenate([[t[0] - phi], grid]))[0]
    best.append((phi, cnt))
allc = np.concatenate([c for _, c in best])
print()
print("2) Zeilen je 164-ms-Durchlauf (ueber alle Phasen):")
print("     Mittel %.1f, Median %.0f, P99 %.0f, Max %.0f" % (allc.mean(), np.median(allc), np.percentile(allc, 99), allc.max()))
print("     Anteil Durchlaeufe mit > 48 Zeilen: %.1f %%" % (100 * np.mean(allc > 48)))
# Rest im Puffer (kumulativ), Positionsdifferenz in mm
rest_mm = []
for phi, cnt in best:
    grid = np.arange(t[0] - phi + T, t[-1] + T, T)
    left = 0
    for c in cnt:
        left = max(0, left + int(c) - 48)
        rest_mm.append(left)
rest = np.array(rest_mm)
print("     Mittlere Restzeilen im Puffer zum Zeitpunkt eines Durchlaufs: %.2f  (P95 %.0f, Max %d)" % (
    rest.mean(), np.percentile(rest, 95), rest.max()))
# Umrechnung in mm: Rest r -> pos[n+r] - pos[n] mit n = erste noch nicht ausgegebene Zeile
idx = np.searchsorted(t, np.arange(t[0], t[-1], 164.0))
mm = np.array([pos[min(i + r, len(pos) - 1)] - pos[i] for i, r in zip(idx[:len(rest)], rest)])
print("     Mittlere Positionsdifferenz dieser Restzeilen: %.3f mm" % mm.mean())
