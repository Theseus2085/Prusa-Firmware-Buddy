#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
float32_drift.py — Drift des Positionszaehlers filament_position_mm (float32) ueber die
Betriebszeit. Der Zaehler wird in init() auf 0 gesetzt und dann bei jedem geplanten Block
um delta_mm.e erhoeht (float32, filwidth.cpp:647); Rueckzuege bilden Schuld.
Kleinere Zuwächse als ein halbes float32-ulp gehen verloren. Hier mit der Blockfolge des
Testdrucks (18140 Bloecke, 1871.7 mm) ab verschiedenen Startpositionen.
"""
import csv
import numpy as np

f32 = np.float32
rows = []
for r in csv.reader(open("testdruck1_kurz_fwlog.csv", encoding="utf-8")):
    if len(r) == 9 and not r[0].startswith("time"):
        rows.append([float(v) for v in r])
L = np.array(rows)
e = np.abs(L[:, 5]) * np.where(L[:, 4] < 0, -1.0, 1.0) / 1520.0
print("Blockfolge Testdruck: %d Bloecke, netto %.1f mm" % (len(L), e.sum()))
print("%12s | %-11s | %-22s | %s" % ("Start [mm]", "ulp [mm]", "Drift nach 1 Druck [mm]", "Bemerkung"))
for start in (0, 1000, 2000, 4000, 8000, 16000, 32000, 100000, 335000):
    p, debt = f32(start), 0.0
    true = float(start)
    for x in e:
        x = float(x)
        if x < 0:
            debt += -x
        else:
            pay = min(debt, x)
            debt -= pay
            fwd = x - pay
            if fwd > 0:
                p = f32(p + f32(fwd))
                true += fwd
    ulp = float(np.nextafter(f32(start), f32(np.inf))) - start if start else float(np.nextafter(f32(1.0), f32(np.inf))) - 1.0
    print("%12d | %.7f | %+ .4f              | 1 mstep = %.5f mm = %.1f ulp" % (start, ulp, float(p) - true, 1 / 1520.0, (1 / 1520.0) / ulp))
