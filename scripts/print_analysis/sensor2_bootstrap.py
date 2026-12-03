#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unsicherheit des Abstands Sensor 2 - Sensor 1 (Uebereinstimmungs-Quote, Bootstrap ueber die Messpunkte)."""
import numpy as np
import delayanalyse as D

rows, rx = D.load()
LAGS = np.arange(130.0, 225.0 + 1e-9, 0.25)
pos = D.firmware_pos(rows, "corr")
t = rows[:, 0]
pts = []
for n, a, b in rx:
    if 0 < n < len(rows) and t[n] - t[n - 1] < 1000 and t[min(n + 1, len(rows) - 1)] - t[n] < 1000:
        x = 0.5 * (pos[n] + pos[n + 1])
        if x > 70.0:
            pts.append((x, a, b))
pts = np.array(pts)
vA, vB = rows[:, 6], rows[:, 7]


def val(vals, x):
    return vals[np.clip(np.searchsorted(pos, x, side="right") - 1, 0, len(vals) - 1)]


def quota(x, v, vals):
    return np.array([np.mean(np.round(val(vals, x + L), 2) == np.round(v, 2)) for L in LAGS])


def peak(q, lo, hi):
    sel = (LAGS >= lo) & (LAGS <= hi)
    k = np.where(sel)[0][np.argmax(q[sel])]
    s2 = sel & (q >= 0.95 * q[k])
    return float((LAGS[s2] * q[s2]).sum() / q[s2].sum())


rng = np.random.default_rng(7)
est = []
for rep in range(600):
    idx = rng.integers(0, len(pts), len(pts))
    a = peak(quota(pts[idx, 0], pts[idx, 1], vA), 132, 150)
    b = peak(quota(pts[idx, 0], pts[idx, 2], vB), 200, 230)
    est.append((a, b, b - a))
est = np.array(est)
a0 = peak(quota(pts[:, 0], pts[:, 1], vA), 132, 150)
b0 = peak(quota(pts[:, 0], pts[:, 2], vB), 200, 230)
print("Messpunkte: %d" % len(pts))
print("Sensor 1 -> A : %.2f mm  (95 %%: %.1f .. %.1f)" % (a0, *np.percentile(est[:, 0], [2.5, 97.5])))
print("Sensor 2 -> B : %.2f mm  (95 %%: %.1f .. %.1f)" % (b0, *np.percentile(est[:, 1], [2.5, 97.5])))
print("Abstand 2 - 1 : %.2f mm  (95 %%: %.1f .. %.1f)   Code: 73.8 mm" % (b0 - a0, *np.percentile(est[:, 2], [2.5, 97.5])))
