#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sensor2_kalibrierung.py — Getreue Eichung der beiden Schaetzer mit der echten Treppenstruktur.

Kuenstliche Sensorzeile an Position x = Wert, den die echte Duesen-Treppenkurve bei
x + L_wahr zeigt. Damit hat das kuenstliche Sensorsignal exakt die Stufen-/Plateau-
Struktur der echten Daten (nur der Versatz ist bekannt). Beide Schaetzer
(Korrelations-Schwerpunkt, Uebereinstimmungs-Quote) muessen L_wahr zurueckgeben.
u = Phasenversatz des (unbekannten) Sensor-Stufenrasters gegenueber dem Messraster.
"""
import numpy as np
import delayanalyse as D

rows, rx = D.load()
LAGS = np.arange(100.0, 260.0 + 1e-9, 0.5)
OFF = (140.0, 213.8)


def centroid(L, r, lo, hi):
    sel = (L >= lo) & (L <= hi) & ~np.isnan(r)
    Ls, Rs = L[sel], r[sel]
    k = np.argmax(Rs)
    w = np.clip(Rs - 0.8 * Rs[k], 0, None)
    return float((Ls * w).sum() / w.sum()), float(Rs[k])


def step_value(pos, vals, x):
    i = np.clip(np.searchsorted(pos, x, side="right") - 1, 0, len(vals) - 1)
    return vals[i]


S = D.Signals(rows, rx, "corr")
pos = S.pos
t = rows[:, 0]
n_all = np.array([r[0] for r in rx])
keep = (n_all > 0) & (n_all < len(rows))
n_all = n_all[keep]
real_rx = [(n, rx[i][1], rx[i][2]) for i, n in enumerate([r[0] for r in rx]) if n > 0 and n < len(rows)]
x_anchor = np.array([pos[n] if t[n] - t[n - 1] > 1000 else 0.5 * (pos[n] + pos[n + 1]) for n, _, _ in real_rx])

print("Getreue Eichung: kuenstlicher Sensorwert = Duesenkurve(x + L_wahr + u), echte Messpositionen")
print("%-6s %-5s | %-34s | %-34s" % ("Achse", "u[mm]", "Korrelations-Schwerpunkt", "Uebereinstimmungs-Quote"))
for ax, name in ((0, "A"), (1, "B")):
    vals = rows[:, 6 + ax]
    for u in (0.0, 0.3, 0.6, 0.9):
        for true_L in OFF:
            syn = np.round(step_value(pos, vals, x_anchor + true_L + u), 2)
            rx_syn = [(n, a, b) for (n, _, _), a, b in zip(real_rx, syn, syn)]
            Sx = D.Signals(rows, rx_syn, "corr")
            res = Sx.scan(ax, ax, LAGS)
            c, r = centroid(LAGS, res[:, 0], true_L - 40, true_L + 40)
            # Quote
            q = np.array([np.mean(np.round(step_value(pos, vals, x_anchor + L), 2) == syn) for L in LAGS])
            sel = (LAGS >= true_L - 40) & (LAGS <= true_L + 40)
            k = np.where(sel)[0][np.argmax(q[sel])]
            s2 = sel & (q >= 0.95 * q[k])
            cq = float((LAGS[s2] * q[s2]).sum() / q[s2].sum())
            print("%-6s %4.1f | wahr %.1f -> gemessen %.2f mm (r=%.3f)   | wahr %.1f -> gemessen %.2f mm (Quote %.0f %%)"
                  % (name, u, true_L, c, r, true_L, cq, 100 * q[k]))
    print()

# ------------------------------------------------------------------ echte Daten mit denselben Schaetzern
print("Echte Daten (Sensor 1 -> A mit L_wahr=140.0, Sensor 2 -> B mit L_wahr=213.8):")
for ax, name, true_L in ((0, "Sensor 1 -> A", 140.0), (1, "Sensor 2 -> B", 213.8)):
    vals = rows[:, 6 + ax]
    res = S.scan(ax, ax, LAGS)
    c, r = centroid(LAGS, res[:, 0], true_L - 40, true_L + 40)
    rv = np.array([a if ax == 0 else b for _, a, b in real_rx])
    q = np.array([np.mean(np.round(step_value(pos, vals, x_anchor + L), 2) == np.round(rv, 2)) for L in LAGS])
    sel = (LAGS >= true_L - 40) & (LAGS <= true_L + 40)
    k = np.where(sel)[0][np.argmax(q[sel])]
    s2 = sel & (q >= 0.95 * q[k])
    cq = float((LAGS[s2] * q[s2]).sum() / q[s2].sum())
    print("  %-13s Korrelation %.2f mm (r=%.3f) | Quote %.2f mm (%.0f %%)" % (name, c, r, cq, 100 * q[k]))
