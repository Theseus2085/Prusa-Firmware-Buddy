#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sensor2_gegenprobe.py — Ist die 1,7-mm-Abweichung von Sensor 2 echt oder ein
Artefakt meiner Auswertung?

Gegenprobe 1 (Eichung der Auswertung): Kuenstliches Sensorsignal mit EXAKT bekanntem
Versatz (Duesenkurve um L verschoben), gleiche Messpunkte, gleiche Auswertung
(delayanalyse.py). Liefert die Auswertung L zurueck?

Gegenprobe 2 (unabhaengiges Verfahren, echte Daten): Uebereinstimmungs-Quote statt
Korrelation. Fuer jede Sensor-Messzeile wird gezaehlt, ob ihr Wert an der Stelle
x + L in der ungebinnten Duesen-Treppenkurve exakt steht. Kein Glätten, kein Raster.
"""
import numpy as np
import delayanalyse as D

rows, rx = D.load()
LAGS = np.arange(100.0, 260.0 + 1e-9, 0.5)


def centroid(L, r, lo, hi):
    sel = (L >= lo) & (L <= hi) & ~np.isnan(r)
    Ls, Rs = L[sel], r[sel]
    k = np.argmax(Rs)
    w = np.clip(Rs - 0.8 * Rs[k], 0, None)
    return float((Ls * w).sum() / w.sum()), float(Rs[k])


# ---------------------------------------------------------------- Gegenprobe 1
print("=== Gegenprobe 1: Auswertung mit kuenstlichem Sensorsignal von bekanntem Versatz ===")
rng = np.random.default_rng(5)
for mode in ("corr",):
    S0 = D.Signals(rows, rx, mode)
    for sa, name in ((0, "Achse A (Kurvenform von Achse A)"), (1, "Achse B (Kurvenform von Achse B)")):
        sx, sd, sv = S0.sensor[sa]
        nx, nd, nv = S0.nozzle[sa]
        for true_L in (140.0, 213.8):
            est = []
            for rep in range(200):
                syn = np.interp(sx + true_L, nx, nv) + rng.normal(0.0, 0.010, len(sx))   # 10 µm Messrauschen
                syn = np.round(syn, 2)                                                   # Log auf 0,01 mm
                S0.sensor[sa] = (sx, D.highpass(sx, syn), syn)
                res = S0.scan(sa, sa, LAGS)
                lo, hi = (true_L - 40, true_L + 40)
                est.append(centroid(LAGS, res[:, 0], lo, hi)[0])
            est = np.array(est)
            print(f"  [{mode}] {name:34s} wahrer Versatz {true_L:6.1f} mm -> gemessen {est.mean():6.2f} mm "
                  f"(Streubereich 5..95 %: {np.percentile(est, 5):.1f} .. {np.percentile(est, 95):.1f})")

# ---------------------------------------------------------------- Gegenprobe 2
print()
print("=== Gegenprobe 2: Uebereinstimmungs-Quote mit der ungebinnten Duesen-Treppenkurve (echte Daten) ===")


def raw_curve(mode):
    pos = D.firmware_pos(rows, mode)
    t = rows[:, 0]
    pts = []
    for n, a, b in rx:
        if 0 < n < len(rows):
            x = pos[n] if t[n] - t[n - 1] > 1000.0 else 0.5 * (pos[n] + pos[n + 1])
            pts.append((x, a, b))
    return pos, np.array(pts)


def value_at(pos, vals, x):
    i = np.clip(np.searchsorted(pos, x, side="right") - 1, 0, len(vals) - 1)
    return vals[i]


for mode in ("raw", "corr"):
    pos, P = raw_curve(mode)
    # nur Messpunkte nach der Aufwaermphase (Achse B synchron ab ca. 60 mm)
    P = P[P[:, 0] > 70.0]
    for col, name, win in ((1, "Sensor 1 -> Duesenwert A", (120, 165)), (2, "Sensor 2 -> Duesenwert B", (195, 235))):
        vals = rows[:, col + 5]
        q = []
        for L in LAGS:
            hit = (np.round(value_at(pos, vals, P[:, 0] + L), 2) == np.round(P[:, col], 2))
            q.append(hit.mean())
        q = np.array(q)
        sel = (LAGS >= win[0]) & (LAGS <= win[1])
        k = np.where(sel)[0][np.argmax(q[sel])]
        # Schwerpunkt der Quote oberhalb 95 % des Maximums
        s2 = sel & (q >= 0.95 * q[k])
        c = float((LAGS[s2] * q[s2]).sum() / q[s2].sum())
        base = q.mean()
        print(f"  [{mode:4s}] {name}: beste Quote {100*q[k]:.1f} % bei L = {LAGS[k]:.1f} mm, "
              f"Schwerpunkt {c:.1f} mm | Quote im Mittel ueber alle L: {100*base:.1f} % | n = {len(P)}")
        if mode == "corr":
            line = []
            for L in range(win[0], win[1] + 1, 2):
                j = int(round((L - LAGS[0]) / 0.5))
                line.append(f"{L}:{100*q[j]:.0f}%")
            print("           " + "  ".join(line))
