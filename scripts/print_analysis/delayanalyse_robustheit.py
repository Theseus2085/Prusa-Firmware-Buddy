#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Robustheitsprüfung der Versatz-Messung (delayanalyse.py muss im selben Ordner liegen)."""
import numpy as np
import delayanalyse as D

rows, rx = D.load()
LAGS = np.arange(80.0, 280.0 + 1e-9, 1.0)


def peak_pos(lags, r, lo, hi):
    """Schwerpunkt der Korrelation oberhalb 80 % des Maximums im Fenster [lo, hi]."""
    sel = (lags >= lo) & (lags <= hi) & ~np.isnan(r)
    L, R = lags[sel], r[sel]
    R = R - 0.0
    k = np.argmax(R)
    w = np.clip(R - 0.8 * R[k], 0, None)
    if w.sum() == 0:
        return L[k], R[k]
    return float((L * w).sum() / w.sum()), float(R[k])


def run(mode, sa, na, lo, hi, anchor=0.5, bin_mm=4.0, hp=250.0):
    old = (D.BIN_MM, D.HP_MM)
    D.BIN_MM, D.HP_MM = bin_mm, hp
    S = D.Signals(rows, rx, mode, anchor=anchor)
    D.BIN_MM, D.HP_MM = old
    res = S.scan(sa, na, LAGS)
    return peak_pos(LAGS, res[:, 0], lo, hi)


cases = [
    # (Label, Modus, Sensorachse, Düsen-/Korrekturachse, Suchfenster)
    ("Sensor 1 -> Düsenwert A", 0, 0, (100, 175)),
    ("Sensor 2 -> Düsenwert B", 1, 1, (170, 260)),
]
print("Peak-Lage (Schwerpunkt der oberen 20 % der Korrelation), Fenster je Fall\n")
print(f"{'Variante':44s} | {'raw: S1->A':>10s} {'S2->B':>7s} {'Differenz':>9s} | {'corr: S1->A':>11s} {'S2->B':>7s} {'Differenz':>9s}")
out = {}
for mode in ("raw", "corr"):
    for label, sa, na, win in cases:
        out[(mode, sa)] = run(mode, sa, na, *win)


def row(label, **kw):
    vals = {}
    for mode in ("raw", "corr"):
        for label2, sa, na, win in cases:
            p, r = run(mode, sa, na, *win, **kw)
            vals[(mode, sa)] = p
    d_raw = vals[("raw", 1)] - vals[("raw", 0)]
    d_cor = vals[("corr", 1)] - vals[("corr", 0)]
    print(f"{label:44s} | {vals[('raw',0)]:10.1f} {vals[('raw',1)]:7.1f} {d_raw:9.1f} | {vals[('corr',0)]:11.1f} {vals[('corr',1)]:7.1f} {d_cor:9.1f}")


row("Basis (Raster 4 mm, Glättung 250 mm)")
row("Raster 2 mm", bin_mm=2.0)
row("Raster 8 mm", bin_mm=8.0)
row("Glättung 150 mm", hp=150.0)
row("Glättung 400 mm", hp=400.0)
row("ohne Trendentfernung", hp=1e9)
row("Zeitanker der Sensorzeile an vorherigem Block", anchor=0.0)
row("Zeitanker der Sensorzeile an naechstem Block", anchor=1.0)

# Split-Half und Geschwindigkeit: direkter mit Signals-Objekt je Modus
print("\nTeilmengen (Basis-Einstellungen):")
for mode in ("raw", "corr"):
    S = D.Signals(rows, rx, mode)
    total = S.pos[-1]
    half = total / 2.0
    masks = {
        "erste Druckhälfte": lambda x: x < half,
        "zweite Druckhälfte": lambda x: x >= half,
    }
    # Vorschubgeschwindigkeit je Sensorpunkt aus dem Abstand (Zeit zwischen RX-Zeilen)
    # -> langsame/schnelle Haelfte ueber Median der lokalen Geschwindigkeit
    t = rows[:, 0]
    rp = []
    d = D.steps_of(rows, mode)
    pos = np.concatenate([[0.0], np.cumsum(d)])
    for n, a, b in rx:
        if 0 < n < len(rows):
            rp.append((0.5 * (pos[n] + pos[n + 1]), n))
    rp = np.array(rp)
    v = []
    for k in range(1, len(rp) - 1):
        dt = (0.5 * (t[int(rp[k + 1, 1]) - 1] + t[int(rp[k + 1, 1])]) - 0.5 * (t[int(rp[k - 1, 1]) - 1] + t[int(rp[k - 1, 1])]))
        dx = rp[k + 1, 0] - rp[k - 1, 0]
        v.append((rp[k, 0], dx / dt * 1000.0 if dt > 0 else 0.0))
    v = np.array(v)
    med = np.median(v[:, 1])
    masks["langsamer Vorschub (unter Median)"] = None
    masks["schneller Vorschub (ueber Median)"] = None
    for name, m in list(masks.items()):
        if m is None:
            slow = name.startswith("langsam")
            def mk(slow=slow, v=v, med=med):
                def f(x):
                    ok = np.zeros(len(x), bool)
                    for i, xi in enumerate(x):
                        j = np.argmin(np.abs(v[:, 0] - xi))
                        vv = v[j, 1]
                        ok[i] = vv <= med if slow else vv > med
                    return ok
                return f
            m = mk()
        vals = []
        for sa, na, win in ((0, 0, (100, 175)), (1, 1, (170, 260))):
            res = S.scan(sa, na, LAGS, mask=m)
            p, r = peak_pos(LAGS, res[:, 0], *win)
            vals.append(p)
        print(f"  [{mode:4s}] {name:36s} S1->A {vals[0]:6.1f}   S2->B {vals[1]:6.1f}   Differenz {vals[1]-vals[0]:6.1f} mm")
    print(f"  [{mode:4s}] Median-Vorschub am Sensor: {med:.2f} mm/s")

# Direkt gegen das Korrektursignal: e_factor / Ellipsenflaeche
print("\nGegen das Korrektursignal (ellipse_area = Basis von e_factor):")
D.BIN_MM, D.HP_MM = 4.0, 250.0
for mode in ("raw", "corr"):
    S = D.Signals(rows, rx, mode)
    pos = np.concatenate([[0.0], np.cumsum(D.steps_of(rows, mode))])
    bx, bv = D.binned(pos[:-1], rows[:, 8])           # Flaeche = Basis von e_factor (duenn = weniger Flaeche)
    S.nozzle.append((bx, D.highpass(bx, bv), bv))      # Index 2 = Korrektur
    vals = []
    for sa, win in ((0, (100, 175)), (1, (170, 260))):
        res = S.scan(sa, 2, LAGS)
        p, r = peak_pos(LAGS, res[:, 0], *win)
        vals.append((p, r))
    print(f"  [{mode:4s}] Sensor 1 -> Korrektur: {vals[0][0]:6.1f} mm (r={vals[0][1]:+.3f})   Sensor 2 -> Korrektur: {vals[1][0]:6.1f} mm (r={vals[1][1]:+.3f})")

# Drall-Check: kreuzweise
print("\nKreuzprüfung (waere ein verdrehtes Filament sichtbar?):")
for mode in ("corr",):
    S = D.Signals(rows, rx, mode)
    for sa, na, name, win in ((0, 1, "Sensor 1 -> Düsenwert B", (0, 400)), (1, 0, "Sensor 2 -> Düsenwert A", (0, 400))):
        res = S.scan(sa, na, np.arange(0.0, 400.0 + 1e-9, 1.0))
        L = np.arange(0.0, 400.0 + 1e-9, 1.0)
        r = res[:, 0]
        ok = ~np.isnan(r)
        k = np.where(ok)[0][np.argmax(r[ok])]
        print(f"  [{mode:4s}] {name}: bestes Lag {L[k]:.0f} mm, r = {r[k]:+.3f}")
