#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sensor2_rastermodell.py — Wie weit MUESSEN die gemessenen Versätze über den Code-Werten
liegen, alleine weil die Firmware nur alle 164 ms (Abfrage-Gate 250 ms -> jeder 2.
Durchlauf, ca. 330 ms) und im 1-mm-Raster misst?

Getreuer Nachbau der Firmware-Messkette auf einem kuenstlichen Filament (bekannte Stufen):
  Sensorprozess S(q) -> Abfrage an der Planungsposition alle `poll` ms -> Eintragung,
  wenn das 1-mm-Raster erreicht ist -> Duesenwert einer Logzeile = letzter eingetragener
  Wert mit Zielposition <= Planungsposition VOR der Zeile (Pop in advance_e, Log-Capture
  davor) -> 'Sensorzeilen' nehmen den LIVE-Wert S an der Abfrageposition.
Auswertung wie in der echten Auswertung (exakter Wertvergleich, gleiche Anker-Regel).
Der Gipfel liegt bei L = Offset + c. c ist die vom Raster erzwungene Verschiebung.
"""
import numpy as np
import delayanalyse as D

rows, rx = D.load()
LAGS = np.arange(130.0, 225.0 + 1e-9, 0.25)
t = rows[:, 0]
pos = D.firmware_pos(rows, "corr")
real = [(n, a, b) for n, a, b in rx if 0 < n < len(rows)]
P_end = pos[1:]
pause = (t[1:] - t[:-1]) > 1000.0


def planning_pos(tau):
    i = np.searchsorted(t, tau, side="right") - 1
    return np.where(i < 0, 0.0, P_end[np.clip(i, 0, len(P_end) - 1)])


def firmware_samples(S, poll):
    taus = np.arange(t[0], t[-1] + 1000.0, poll)
    P = planning_pos(taus)
    q, v, nxt = [], [], -1e9
    for tau, p in zip(taus, P):
        if p + 1e-4 >= nxt:
            q.append(p); v.append(S(p)); nxt = p + 1.0
    return np.array(q), np.array(v)


def nozzle_rows(q, v, off):
    """Wert je Logzeile: letzter Sample mit Ziel <= pos[i] (pos[i] = Position vor Zeile i)."""
    k = np.searchsorted(np.asarray(q) + off, pos[:-1], side="right") - 1
    out = np.full(len(k), np.nan)
    ok = k >= 0
    out[ok] = np.asarray(v)[k[ok]]
    return out


def staircase(rng, mean_plateau):
    qs = np.cumsum(rng.exponential(mean_plateau, 9000)) - 500.0
    vs = 1.75 + np.round(np.cumsum(rng.choice([-0.01, 0.01], 9000)) * 0.5, 2)
    return lambda x: vs[np.clip(np.searchsorted(qs, x, side="right") - 1, 0, len(vs) - 1)]


def peak(q_, lo, hi):
    sel = (LAGS >= lo) & (LAGS <= hi)
    k = np.where(sel)[0][np.argmax(q_[sel])]
    s2 = sel & (q_ >= 0.95 * q_[k])
    return float((LAGS[s2] * q_[s2]).sum() / q_[s2].sum())


def row_value(nr, x):
    i = np.clip(np.searchsorted(pos, x, side="right") - 1, 0, len(nr) - 1)
    return nr[i]


rng = np.random.default_rng(11)
print("Modell: Live-Sensorzeilen gegen Duesen-Treppenkurve (zeilengenau), exakter Wertvergleich")
print("%-8s %-8s | %-26s | %-26s" % ("Poll ms", "Plateau", "Sensor 1 (Offset 140.0)", "Sensor 2 (Offset 213.8)"))
REPS = 60
for poll in (330, 300):
    for mp, shape in ((3.4, "A-Form"), (4.3, "B-Form")):
        out = {0: [], 1: []}
        for rep in range(REPS):
            S = staircase(rng, mp)
            q, v = firmware_samples(S, poll)
            xs, live = [], []
            for n, _, _ in real:
                if n >= len(rows):
                    continue
                if pause[n - 1]:
                    tau, x = t[n - 1] + 1.0, pos[n]
                else:
                    tau, x = 0.5 * (t[n - 1] + t[n]), 0.5 * (pos[n] + pos[n + 1])
                if 70.0 < x < pos[-1] - 220.0:
                    xs.append(x); live.append(S(planning_pos(tau)))
            xs, live = np.array(xs), np.array(live)
            for ax, off in ((0, 140.0), (1, 213.8)):
                nr = nozzle_rows(q, v, off)
                qq = np.array([np.mean(np.round(row_value(nr, xs + L), 2) == np.round(live, 2)) for L in LAGS])
                out[ax].append(peak(qq, off - 8, off + 8) - off)
        print("%-8d %-8s | +%0.2f mm (±%.2f)          | +%0.2f mm (±%.2f)" % (
            poll, shape, np.mean(out[0]), np.std(out[0]), np.mean(out[1]), np.std(out[1])))
print()
print("GEMESSEN (exakter Wertvergleich, Bootstrap): Sensor 1 +1.25 mm, Sensor 2 +1.10 mm ueber den Code-Werten;")
print("Abstand Sensor 2 - Sensor 1: 73.65 mm (95 %: 73.1 .. 74.2), Code 73.8 mm.")
