#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fehler_roh.py — auswertung_fehler.png-Variante OHNE Rollmedian (nur Rohdaten)."""
import csv
import math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MSTEPS = 1520.0
NOMINAL = 1.75
NOMINAL_AREA = math.pi / 4.0 * NOMINAL * NOMINAL

rows = []
with open("testdruck1_kurz_fwlog.csv", encoding="utf-8") as f:
    for r in csv.reader(f):
        if len(r) == 9 and not r[0].startswith("time"):
            rows.append([float(v) for v in r])
rows = np.array(rows)
t, x, y, ef, mraw, mcorr, a, b, area = rows.T

purge = y < 0.0
warm_end = None
run = 0
for i in range(len(rows)):
    if abs(b[i] - NOMINAL) > 0.01:
        run += 1
        if run >= 5:
            warm_end = i - 4
            break
    else:
        run = 0
cum = 0.0
strict_end = warm_end
for i in range(warm_end, len(rows)):
    cum += mraw[i] / MSTEPS
    if cum >= 214.0:
        strict_end = i
        break

t0 = t[~purge][0]
t_rel = (t - t0) / 1000.0
ok = ~purge

err_theo = 100.0 * (area / NOMINAL_AREA - 1.0)
err_rest = 100.0 * (area * ef / NOMINAL_AREA - 1.0)
S = np.zeros(len(rows), dtype=bool)
S[strict_end:] = True
S &= ~purge

fig, ax = plt.subplots(figsize=(12, 5.5))
ax.axvspan(t_rel[0], t_rel[warm_end], color="0.9", zorder=0)
ax.axvspan(t_rel[warm_end], t_rel[strict_end], color="moccasin", alpha=0.55, zorder=0)
ax.plot(t_rel[ok], err_theo[ok], lw=0.35, alpha=0.55, color="tab:red",
        label=f"theoretisch ohne Korrektur (Rohdaten, Mittel |F| = {np.abs(err_theo[S]).mean():.2f} %)")
ax.plot(t_rel[ok], err_rest[ok], lw=0.35, alpha=0.55, color="tab:green",
        label=f"Rest trotz Korrektur (Rohdaten, Mittel |F| = {np.abs(err_rest[S]).mean():.2f} %)")
ax.axhline(0, color="k", lw=0.8)
ax.set_xlabel("Druckzeit [s]")
ax.set_ylabel("volumetrischer Fehler [%]")
ax.set_title("Fehler vor und nach Extrusionskorrektur — Rohdaten je Planner-Block (ohne Glättung)")
ax.legend(loc="upper right")
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig("auswertung_fehler_roh.png", dpi=150)
print("geschrieben: auswertung_fehler_roh.png")
