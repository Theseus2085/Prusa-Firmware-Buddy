#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
backlog_effekt.py — Physische Auswirkung der Planer-Vorlaufmenge (Backlog) auf die
räumliche Zuordnung.

Befund: filament_position_mm wird beim PLANEN eines Blocks weitergestellt
(planner.cpp, _populate_block -> filwidth.advance_e). Der Planer hält seine Schlange
aber gefüllt (BLOCK_BUFFER_SIZE 32 -> bis zu 31 Blöcke geplant, aber noch nicht
ausgeführt). Zum Zeitpunkt der Sensorabfrage ist die Planungsposition also um die
E-Menge der Schlange (Q) vor der tatsächlich geförderten Filamentmenge. Die Probe
gehört dadurch im Physischen zu einem Querschnitt, der Q mm weiter hinten liegt:
die Korrektur wirkt Q mm zu spät.

Hier: Q aus dem Log (rollierende Summe der geförderten Länge über 31 Blöcke) und
der verbleibende volumetrische Fehler, wenn man die Zuordnung um Q verschiebt.
"""
import csv
import numpy as np

M = 1520.0
A_NOM = np.pi / 4.0 * 1.75 ** 2
CLAMP = 0.20

rows = []
for r in csv.reader(open("testdruck1_kurz_fwlog.csv", encoding="utf-8")):
    if len(r) == 9 and not r[0].startswith("time"):
        rows.append([float(v) for v in r])
L = np.array(rows)
e_raw = L[:, 4]
e_del = np.abs(L[:, 5]) * np.where(e_raw < 0, -1.0, 1.0) / M
import delayanalyse as D
pos = D.firmware_pos(L, "corr")                          # pos[i] = vor Zeile i, monoton (Rueckzug-Ausgleich)

# Streng gueltige Extrusionsbloecke = Zeilen der Clean-CSV (Match ueber time_ms,x,y);
# die CSV enthaelt nur Bloecke mit msteps_raw > 0 (14360 von 15234 Zeilen ab strict_end)
clean = [r for r in csv.reader(open("testdruck1_kurz_clean.csv", encoding="utf-8"))]   # cwd = Testdruck-Datenordner
hdr = clean[0]; clean = clean[1:]
print("Clean-Spalten:", hdr)
ci = {h: k for k, h in enumerate(hdr)}
key = lambda t, x, y: (int(round(float(t))), round(float(x), 2), round(float(y), 2))
full_key = {}
for i in range(len(L)):
    full_key.setdefault(key(L[i, 0], L[i, 1], L[i, 2]), []).append(i)
sel = []
for r in clean:
    for i in full_key.get(key(r[ci["time_ms"]], r[ci["x_mm"]], r[ci["y_mm"]]), []):
        sel.append(i)
sel = np.unique(np.array(sel))
print("Streng gueltige Zeilen im Log gefunden: %d von %d (CSV %d)" % (len(sel), len(L), len(clean)))

a_val, b_val = L[:, 6], L[:, 7]
ef = L[:, 3]


area_step = np.pi / 4.0 * a_val * b_val                  # Pop-Werte je Zeile, stufig
cint = np.concatenate([[0.0], np.cumsum(area_step * np.diff(pos))])   # kumulatives Integral


def area_mean(p0, length):
    """Laengengewichtetes Mittel der Flaeche (Pop-Werte) ueber [p0, p0+length]."""
    p0 = np.asarray(p0, float)
    c0 = np.interp(p0, pos, cint)
    c1 = np.interp(np.minimum(p0 + length, pos[-1]), pos, cint) + area_step[-1] * np.maximum(p0 + length - pos[-1], 0.0)
    return (c1 - c0) / length


# Q: rollierende Summe (vorzeichenbehaftet) der letzten 31 Blöcke (BLOCK_BUFFER_SIZE 32 - 1)
NQ = 31
cs = np.concatenate([[0.0], np.cumsum(e_del)])
Q = np.array([cs[i] - cs[max(0, i - NQ)] for i in range(len(L) + 1)])   # Q[i] = Schlange vor Zeile i
qs = Q[sel]
print()
print("Backlog Q (E-Menge der 31 letzten geplanten Bloecke), streng gueltiger Bereich:")
print("  Median %.2f mm  Mittel %.2f mm  P5 %.2f  P95 %.2f  Max %.2f mm" % (
    np.median(qs), qs.mean(), *np.percentile(qs, [5, 95]), qs.max()))
print("  Blocklaenge (gefördert) im Mittel %.3f mm, Median %.3f mm" % (e_del[sel].mean(), np.median(np.abs(e_del[sel]))))

p = pos[sel]
unclamped = np.abs(ef[sel] - 1.0) < CLAMP - 1e-6
fwd = (e_raw[sel] > 0) & (e_del[sel] > 0)
use = unclamped & fwd


def residual(shift):
    """Volumetrischer Fehler je Block bei verschobener Zuordnung (shift > 0 = Korrektur wirkt shift mm zu spaet).
    Laengengewichtet (Fehler pro mm Filament) und je Block; Bloecke am Log-Ende, deren verschobenes
    Intervall nicht mehr im Log liegt, entfallen."""
    sh = shift if np.ndim(shift) else np.full(len(p), float(shift))
    ln = np.abs(e_del[sel])
    m = use & (p + sh + ln <= pos[-1])
    true_area = area_mean(p[m] + sh[m], ln[m])
    e = 100.0 * (ef[sel][m] * true_area / A_NOM - 1.0)
    w = ln[m]
    return float((np.abs(e) * w).sum() / w.sum()), float(np.max(np.abs(e))), float(e.mean()), m.sum()


print()
print("Volumetrischer Restfehler (streng gueltig, ohne Klemm-Bloecke), je angenommener Verschiebung der Zuordnung:")
print("  %10s | %-34s | %-14s" % ("Shift mm", "laengengewichtet |F| / max |F|", "Mittel F"))
for s_ in (0.0, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0):
    m, mx, mean, n = residual(s_)
    print("  %10.1f | %6.3f %% / %6.3f %%                | %+6.3f %%   (n=%d)" % (s_, m, mx, mean, n))
# Zeitabhaengig: Q zum Zeitpunkt der Probe (ca. 140 mm frueher geplante Zeile)
j = np.searchsorted(pos, p - 140.0)
m, mx, mean, n = residual(Q[j])
print("  %10s | %6.3f %% / %6.3f %%                | %+6.3f %%   (Q je Block zum Probenahme-Zeitpunkt, 140 mm vorher; n=%d)" % ("Q (dyn.)", m, mx, mean, n))
