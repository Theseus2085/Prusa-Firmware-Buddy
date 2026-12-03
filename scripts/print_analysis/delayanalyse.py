#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
delayanalyse.py — Verzögerung Sensor 1 / Sensor 2 -> Düse NUR aus den Messdaten
(kein Firmware-Code benutzt).

Idee: Das Filament läuft erst am Sensor vorbei, später an der Düse. Ein Muster im
Sensor-Rohwert (RX-Echo `FilWidth RX`, alle 5 s, Echtzeit) muss also später im
Düsenwert (FWLOG axis_a/axis_b) wieder auftauchen. Der Abstand beider Muster in
kumulativen Filament-Schritten = Verzögerung.

Gemeinsame Achse ist die Planungs-Position: kumulative Steps der FWLOG-Zeilen.
Die RX-Zeilen tragen keinen Zeitstempel, liegen im Mitschnitt aber zwischen zwei
FWLOG-Zeilen, deren time_ms den Zeitpunkt eingrenzen.

Nutzung:  python delayanalyse.py            (alle Varianten)
"""
import re
import numpy as np

M = 1520.0  # Microsteps pro mm (380 steps/mm * 4)
RAW = "testdruck1_kurz_raw.log"
RX_RE = re.compile(r"FilWidth RX axis_a_mm=([\d.]+) axis_b_mm=([\d.]+)")
HP_MM = 250.0        # Trend entfernen: Abweichung vom gleitenden Mittel (+-250 mm)
BIN_MM = 4.0         # RX-Punkte auf 4-mm-Raster mitteln
LAGS = np.arange(-300.0, 450.0 + 1e-9, 1.0)


def load(path=RAW):
    rows, rx = [], []
    for raw in open(path, encoding="utf-8", errors="replace"):
        s = raw.rstrip("\r\n")
        if s.startswith("FWLOG,") and not s.startswith("FWLOG,time_ms"):
            f = s.split(",")[1:]
            try:
                rows.append([float(v) for v in f])
            except ValueError:
                pass
            continue
        m = RX_RE.search(s)
        if m:
            rx.append((len(rows), float(m.group(1)), float(m.group(2))))
    return np.array(rows), rx


def steps_of(rows, mode):
    """Filamentlänge je Zeile: 'raw' = angefordert (msteps_raw), 'corr' = gefördert."""
    if mode == "raw":
        return rows[:, 4] / M
    return np.abs(rows[:, 5]) * np.where(rows[:, 4] < 0, -1.0, 1.0) / M


def firmware_pos(rows, mode):
    """Planungs-Position vor Zeile i, so wie die Firmware sie fuehrt (advance_e mit
    Rueckzug-Ausgleich: negative Zuege bilden Schuld, positive Zuege tilgen sie zuerst).
    Im Gegensatz zur einfachen Summe ist diese Position monoton."""
    d = steps_of(rows, mode)
    pos = np.zeros(len(d) + 1)
    debt = 0.0
    for i, e in enumerate(d):
        if e < 0:
            debt += -e
            pos[i + 1] = pos[i]
        else:
            pay = min(debt, e)
            debt -= pay
            pos[i + 1] = pos[i] + (e - pay)
    return pos


def binned(x, v, width=None):
    width = BIN_MM if width is None else width
    """Mittel je Positions-Bin (verhindert Uebergewicht stehender Phasen)."""
    x, v = np.asarray(x, float), np.asarray(v, float)
    k = np.floor(x / width).astype(int)
    ks = np.unique(k)
    return (ks + 0.5) * width, np.array([v[k == kk].mean() for kk in ks])


def highpass(x, v, half=None):
    half = HP_MM if half is None else half
    """Abweichung vom gleitenden Mittel ueber +-half mm."""
    order = np.argsort(x)
    xs, vs = x[order], v[order]
    out = np.empty_like(vs)
    lo = 0
    for i in range(len(xs)):
        while xs[i] - xs[lo] > half:
            lo += 1
        hi = i
        while hi + 1 < len(xs) and xs[hi + 1] - xs[i] <= half:
            hi += 1
        out[i] = vs[i] - vs[lo:hi + 1].mean()
    res = np.empty_like(vs)
    res[order] = out
    return res


class Signals:
    """Sensor- und Düsenkurve je Achse auf der Planungs-Position."""

    def __init__(self, rows, rx, mode, anchor=0.5):
        pos = firmware_pos(rows, mode)                   # pos[i] = vor Zeile i (monoton)
        t = rows[:, 0]
        xs = []
        for n, a, b in rx:
            if n == 0 or n >= len(rows):
                continue                                   # ohne Zeitanker
            t0, t1 = t[n - 1], t[n]
            # Pause (Heizen/MBL): Filament steht -> Position vor der naechsten Zeile.
            # Sonst liegt der Zeitpunkt zwischen beiden Planungszeitpunkten (Mitte).
            # anchor: 0 = Position vor dem naechsten Block, 1 = dahinter
            xs.append((pos[n] if t1 - t0 > 1000.0 else pos[n] + anchor * (pos[n + 1] - pos[n]), a, b))
        rp = np.array(xs)
        self.mode = mode
        self.sensor = []
        for c in (1, 2):
            bx, bv = binned(rp[:, 0], rp[:, c])
            self.sensor.append((bx, highpass(bx, bv), bv))
        self.nozzle = []
        for c in (6, 7):
            bx, bv = binned(pos[:-1], rows[:, c])
            self.nozzle.append((bx, highpass(bx, bv), bv))
        self.t = t
        self.pos = pos

    def corr(self, sensor_axis, nozzle_axis, lag, mask=None):
        """Pearson(r) zwischen Sensor(x) und Düse(x + lag)."""
        sx, sd, _ = self.sensor[sensor_axis]
        nx, nd, _ = self.nozzle[nozzle_axis]
        xq = sx + lag
        ok = (xq >= nx[0]) & (xq <= nx[-1])
        if mask is not None:
            ok &= mask(sx)
        if ok.sum() < 30:
            return np.nan, int(ok.sum())
        n_at = np.interp(xq[ok], nx, nd)
        s_at = sd[ok]
        den = np.sqrt((s_at ** 2).sum() * (n_at ** 2).sum())
        return (float((s_at * n_at).sum() / den) if den > 0 else np.nan), int(ok.sum())

    def scan(self, sensor_axis, nozzle_axis, lags=LAGS, mask=None):
        return np.array([self.corr(sensor_axis, nozzle_axis, l, mask) for l in lags])


def peak(lags, r, around):
    """Bestes Lag in einem Fenster um `around` plus Breite der Halbhoehe."""
    sel = (lags >= around - 60) & (lags <= around + 60) & ~np.isnan(r)
    if not sel.any():
        return None
    k = np.where(sel)[0][np.argmax(r[sel])]
    rmax = r[k]
    near = (lags >= around - 60) & (lags <= around + 60) & (r >= 0.5 * rmax)
    return lags[k], rmax, lags[near].min(), lags[near].max()


if __name__ == "__main__":
    rows, rx = load()
    print(f"FWLOG-Zeilen {len(rows)}, RX-Zeilen {len(rx)}")
    for mode in ("raw", "corr"):
        S = Signals(rows, rx, mode)
        print(f"\n=== Filamentlänge aus msteps_{mode}  (Druck gesamt {S.pos[-1]:.1f} mm) ===")
        for sa, name in ((0, "Sensor 1 -> Achse A"), (1, "Sensor 2 -> Achse B")):
            res = S.scan(sa, sa)
            lags, r, n = LAGS, res[:, 0], res[:, 1].astype(int)
            ok = ~np.isnan(r)
            k = np.nanargmax(r)
            print(f"{name}: Maximum bei Lag {lags[k]:+.0f} mm, r = {r[k]:+.3f} (n={n[k]})")
            # Text-Korrelogramm alle 10 mm
            line = []
            for L in range(-300, 451, 10):
                v = r[np.where(lags == L)[0][0]]
                bar = "#" * int(max(0.0, v) * 60)
                line.append(f"   {L:+5d} mm  {v:+.3f} {bar}")
            print("\n".join(line))
