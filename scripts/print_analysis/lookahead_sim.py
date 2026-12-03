#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
lookahead_sim.py — Auswirkung der Integrationslänge im Lookahead-Integral.

Befund: Die Queue-Positionen werden in GEFÖRDERTEM Filament gezählt
(planner.cpp 1486: delta_mm.e = de * e_factor * mm_per_mstep -> advance_e, Zeile 1777).
Das Lookahead-Integral läuft aber über die ANGEFORDERTE Blocklänge
(planner.cpp 1429: abs_e_mm = |de * mm_per_mstep|). Ein Block fördert
e_raw * e_factor, das Integrationsfenster ist damit um den Faktor e_factor zu kurz
(bei duennem Filament mit +10 % Korrektur fehlen 9 % der Blocklänge).

Die Firmware-Logik wird hier nachgebaut (1-mm-Messraster mit Zielpositionen,
Pop an der Zielposition, Integral über ein wählbares Fenster, Korrekturfaktor
mit +-20-%-Begrenzung, Positionsfortschreibung mit Rückzug-Ausgleich) und verglichen:
  ist   Fenster = e_raw                              (aktueller Code)
  fix   Fenster = e_raw * e_factor des Vorgängerblocks
  it2   wie fix, danach ein zweiter Integrationsschritt mit dem eben erhaltenen Faktor
gegen das Ideal: Integral über die tatsächlich geförderte Blocklänge.
"""
import csv
import numpy as np

M = 1520.0
OFF1, OFF2 = 140.0, 213.8
A_NOM = np.pi / 4.0 * 1.75 ** 2
CLAMP = 0.20
MODES = ("ist", "fix", "it2")


def load_log(path="testdruck1_kurz_fwlog.csv"):
    rows = []
    for r in csv.reader(open(path, encoding="utf-8")):
        if len(r) == 9 and not r[0].startswith("time"):
            rows.append([float(v) for v in r])
    rows = np.array(rows)
    e_raw = rows[:, 4] / M
    e_del = np.abs(rows[:, 5]) * np.where(rows[:, 4] < 0, -1.0, 1.0) / M
    pos = np.concatenate([[0.0], np.cumsum(e_del)])
    return rows, e_raw, pos


class StepCurve:
    """Stückweise konstante Fläche A(x) mit exaktem kumulativem Integral."""

    def __init__(self, edges, areas, before):
        o = np.argsort(edges, kind="stable")
        self.e = np.asarray(edges, float)[o]
        self.a = np.asarray(areas, float)[o]
        self.c = np.concatenate([[0.0], np.cumsum(self.a[:-1] * np.diff(self.e))])
        self.before = before

    @staticmethod
    def from_axes(ta, va, tb, vb, before):
        """A(x) = pi/4 * a(x) * b(x); a und b wechseln an ihren eigenen Zielpositionen."""
        ta, va, tb, vb = (np.asarray(v) for v in (ta, va, tb, vb))
        oa, ob = np.argsort(ta), np.argsort(tb)
        ta, va, tb, vb = ta[oa], va[oa], tb[ob], vb[ob]
        e = np.unique(np.concatenate([ta, tb]))

        def at(t, v):
            k = np.searchsorted(t, e, side="right") - 1
            out = np.full(len(e), np.nan)
            ok = k >= 0
            out[ok] = v[k[ok]]
            return out, ok

        a_at, ok_a = at(ta, va)
        b_at, ok_b = at(tb, vb)
        first = np.where(ok_a & ok_b)[0]
        if len(first) == 0:
            return StepCurve([0.0, 1.0], [before, before], before)
        f = first[0]
        a_at[:f] = 1.75
        b_at[:f] = 1.75
        return StepCurve(e, np.pi / 4.0 * a_at * b_at, before)

    def integral(self, x):
        x = np.asarray(x, float)
        inside = np.interp(x, self.e, self.c)
        return np.where(x <= self.e[0], self.before * x,
                        self.before * self.e[0] + inside + self.a[-1] * np.maximum(x - self.e[-1], 0.0))

    def mean(self, u, L):
        return (self.integral(u + L) - self.integral(u)) / L


def profile_from_log(rows, pos):
    """Filamentverlauf (a, b) als Treppenfunktion der Position, aus dem Log."""
    fwd = (rows[:, 4] > 0) & (np.diff(pos)[:len(rows)] > 0)
    x0 = pos[:-1][fwd]
    order = np.argsort(x0, kind="stable")
    x0 = x0[order]
    a = rows[fwd][order][:, 6]
    b = rows[fwd][order][:, 7]
    _, idx = np.unique(x0, return_index=True)
    return np.append(x0[idx], pos[-1]), a[idx], b[idx]


def sample_curve(xa, a, b, seed=3, jitter=0.5, start=0.0):
    """Messraster: pro 1-mm-Bin ein Wert, an zufälliger Stelle innerhalb des Bin erfasst."""
    rng = np.random.default_rng(seed)
    n = int(np.floor(xa[-1] - OFF2 - 1.0 - start))
    q = start + np.arange(n) + rng.uniform(0.0, jitter, n)
    ta, tb = q + OFF1, q + OFF2
    va = a[np.searchsorted(xa, ta, side="right") - 1]
    vb = b[np.searchsorted(xa, tb, side="right") - 1]
    return StepCurve.from_axes(ta, va, tb, vb, A_NOM)


def aggregate(e_raw, min_len):
    """Log-Blöcke zu größeren Blöcken zusammenfassen (kein Rückzug innerhalb eines Blocks)."""
    out, acc = [], 0.0
    for e in e_raw:
        if e < 0:
            if acc > 0:
                out.append(acc)
            out.append(e)
            acc = 0.0
            continue
        acc += e
        if acc >= min_len:
            out.append(acc)
            acc = 0.0
    if acc > 0:
        out.append(acc)
    return np.array(out)


def simulate(curve, e_raw, mode, warmup=320.0):
    pos, debt, ef_prev = 0.0, 0.0, 1.0
    err, clamped = [], []
    for e in e_raw:
        window = abs(e) if mode == "ist" else abs(e) * ef_prev
        ratio = float(np.clip(A_NOM / float(curve.mean(pos, window)) - 1.0, -CLAMP, CLAMP))
        if mode == "it2":
            ratio = float(np.clip(A_NOM / float(curve.mean(pos, abs(e) * (1.0 + ratio))) - 1.0, -CLAMP, CLAMP))
        ef = 1.0 + ratio
        e_del = e * ef
        was_debt = debt > 0.0
        if e_del < 0:
            debt += -e_del
            fwd = 0.0
        else:
            fwd = e_del
            pay = min(debt, fwd)
            debt -= pay
            fwd -= pay
        if e > 0 and not was_debt and fwd > 0 and pos >= warmup:
            true_avg = float(curve.mean(pos, fwd))
            err.append((ef * true_avg / A_NOM - 1.0) * 100.0)
            clamped.append(abs(ratio) >= CLAMP - 1e-9)
        pos += fwd
        ef_prev = ef
    return np.array(err), np.array(clamped, bool)


def show(label, curve, e_raw):
    print()
    print("--- %s ---" % label)
    res = {}
    for mode in MODES:
        err, cl = simulate(curve, e_raw, mode)
        u = err[~cl]
        res[mode] = np.mean(np.abs(u))
        print("  %s: Mittel |F| %.4f %%  P99 %.3f %%  Max %.3f %%   |  Bloecke ueber 0.05 %%: %4d, ueber 0.10 %%: %3d  (n=%d)"
              % (mode, np.mean(np.abs(u)), np.percentile(np.abs(u), 99), np.max(np.abs(u)),
                 int((np.abs(u) > 0.05).sum()), int((np.abs(u) > 0.10).sum()), len(u)))
    print("  -> mittlerer Fehler mit 'fix' %.0fx kleiner als heute" % (res["ist"] / max(res["fix"], 1e-12)))
    return res


def main():
    rows, e_raw, pos = load_log()
    xa, a, b = profile_from_log(rows, pos)
    print("Log: %d Bloecke, %.1f mm gefördert; Filamentverlauf aus dem Log: %d Stufen" % (len(rows), pos[-1], len(xa) - 1))
    print("Blocklänge angefordert (mm): Median %.3f  P90 %.3f  Max %.3f"
          % tuple(np.percentile(e_raw[e_raw > 0], [50, 90, 100])))
    curve = sample_curve(xa, a, b, seed=3)
    for min_len, name in ((0.0, "echte Blockfolge (Testdruck)"), (0.5, "Bloecke >= 0.5 mm angefordert"),
                          (1.0, "Bloecke >= 1 mm"), (2.5, "Bloecke >= 2.5 mm"), (5.0, "Bloecke >= 5 mm")):
        show(name, curve, aggregate(e_raw, min_len))

    print()
    print("=== Kuenstliches Filament: Durchmesser schwankt +-3 % mit 10 mm Periode ===")
    xs = np.arange(0.0, 4000.0, 0.02)
    d = 1.75 * (1.0 + 0.03 * np.sin(2 * np.pi * xs / 10.0))
    a_s = np.append(xs, xs[-1] + 0.02)
    print("  je 20 versetzte Phasenlagen; je Variante 'Mittel |F| / Max' in %%; ist = heutiger Code, fix = 1 Schritt, it2 = 2 Schritte")
    print("  %12s | %-40s | %-40s" % ("Blocklaenge", "Filament im Mittel nominal (Faktor~1.00)", "duenn (Faktor~1.09)"))
    for L in (0.16, 0.5, 1.0, 2.5, 5.0, 10.0):
        cells = []
        for thin in (False, True):
            dd = d * 0.958 if thin else d
            cell = []
            for mode in MODES:
                allerr = []
                for k in range(20):
                    cv = sample_curve(a_s, dd, dd, seed=11 + k, start=k * 0.5)
                    e = np.full(int(3600.0 / L), L)
                    err, cl = simulate(cv, e, mode, warmup=320.0)
                    allerr.append(err[~cl])
                r = np.concatenate(allerr)
                cell.append("%s %.4f / %.3f" % (mode, np.mean(np.abs(r)), np.max(np.abs(r))))
            cells.append("  ".join(cell))
        print("  %12.2f | %-40s | %-40s" % (L, cells[0], cells[1]))


if __name__ == "__main__":
    main()
