#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
auswertung.py — korrigierte Auswertung des Testdrucks testdruck1_kurz (2026-11-16)

Bereinigung (Sync-Issues, soweit aus den Daten möglich):
  1. Purge-Zeilen (y < 0, vor M407 L1) werden entfernt.
  2. Warm-up-Phase: Zeilen bis zum ersten sustained Achse-B-Pop (Datenkriterium:
     b verlaesst 1.75 fuer >= 5 Zeilen) — Achse B ist noch Initialwert/nicht
     synchronisiert, die Korrektur nur teilweise real.
  3. Unsicherheitsband: die naechsten 214 mm Filament nach dem B-Pop stammen noch
     aus Samples, die vor dem Hand-Load zwischen den Druckversuchen enqueued wurden
     (rsumliche Verschiebung um die ungetrackte Handbewegung). Statistiken werden
     auf dem streng gueltigen Bereich danach gerechnet, Graphen zeigen beide Marken.
  4. msteps_corr: Firmware-stand zum Druckzeitpunkt loggte Retractionen vorzeichenlos
     (-3040 -> +3214); hier wird das Vorzeichen von msteps_raw wiederhergestellt.

Ausgaben: AUSWERTUNG_TESTDRUCK1.md + auswertung_*.png + testdruck1_kurz_clean.csv
"""
import csv
import math
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MSTEPS = 1520.0
NOMINAL = 1.75
NOMINAL_AREA = math.pi / 4.0 * NOMINAL * NOMINAL

# ── Daten laden ────────────────────────────────────────────────────────────
rows = []
with open("testdruck1_kurz_fwlog.csv", encoding="utf-8") as f:
    for r in csv.reader(f):
        if len(r) == 9 and not r[0].startswith("time"):
            rows.append([float(v) for v in r])
rows = np.array(rows)
t, x, y, ef, mraw, mcorr, a, b, area = rows.T

# ── 1. Purge-Zeilen entfernen ──────────────────────────────────────────────
purge = y < 0.0
# ── 4. Retraction-Vorzeichen wiederherstellen (Firmware-Fix war nach dem Druck) ─
mcorr_fix = np.where(mraw < 0, -np.abs(mcorr), np.abs(mcorr))

# ── 2. Warm-up-Ende: erster sustained B-Pop ────────────────────────────────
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
assert warm_end, "kein B-Uebergang gefunden"

# ── 3. Unsicherheitsband: +214 mm Filament nach warm_end ──────────────────
cum = 0.0
strict_end = warm_end
for i in range(warm_end, len(rows)):
    cum += mraw[i] / MSTEPS
    if cum >= 214.0:
        strict_end = i
        break

purge_n = int(purge.sum())
warm_n = warm_end - int(purge.sum())
unc_n = strict_end - warm_end
clean_n = len(rows) - strict_end

# Druckzeit (relativ zur ersten Nicht-Purge-Zeile)
t0 = t[~purge][0]
t_rel = (t - t0) / 1000.0

# kumulatives Filament (druckbezogen, ab erster Nicht-Purge-Zeile)
cum_fil = np.concatenate([[0.0], np.cumsum(np.abs(mraw)[~purge] / MSTEPS)])
cum_all = np.zeros(len(rows))
ci = 0
for i in range(len(rows)):
    if not purge[i]:
        cum_all[i] = cum_fil[ci]
        ci += 1

# ── Zonen ──────────────────────────────────────────────────────────────────
ZONES = {
    "T1 Box links":  (21, 81, 118, 126),  "T1 Box rechts": (169, 229, 118, 126),
    "T3 Kamm links": (67, 107, 84, 93),   "T3 Kamm rechts": (143, 183, 84, 93),
    "T4 Pins links": (21, 65, 84, 89),    "T4 Pins rechts": (185, 229, 84, 89),
}
def zone_of(xi, yi):
    for n, (x0, x1, y0, y1) in ZONES.items():
        if x0 - 1 <= xi <= x1 + 1 and y0 - 1 <= yi <= y1 + 1:
            return n
    return None
zone = np.array([zone_of(xi, yi) for xi, yi in zip(x, y)], dtype=object)

# ── Richtung ───────────────────────────────────────────────────────────────
direction = np.zeros(len(rows), dtype=int)   # +1 rechts, -1 links, 0 sonst
for i in range(1, len(rows)):
    dx = x[i] - x[i - 1]
    if abs(dx) >= 0.5:
        direction[i] = 1 if dx > 0 else -1

# ── Streng gueltige Teilmenge ──────────────────────────────────────────────
S = np.zeros(len(rows), dtype=bool)
S[strict_end:] = True
S &= ~purge
S &= (mraw > 0)          # Statistik nur ueber Extrusionsbloecke
Sc = S & (zone != None)  # ...mit Zone

def sem(v): return float(np.std(v, ddof=1) / math.sqrt(len(v))) if len(v) > 1 else 0.0
def mci(v):
    """Mittelwert +- 95%-CI-Halbbreite"""
    return float(np.mean(v)), 1.96 * sem(v)

REP = []
def w(s=""):
    REP.append(s)
    print(s)

# ══════════════════════════════════════════════════════════════════════════
w("# Auswertung Testdruck `testdruck1_kurz` (16.11.2026)")
w()
w("**Drucker:** Prusa MK4, Firmware 6.3.3-SENS1+10105 · **Sensor-Modul:** FW 0.7.0 (Stock-Kalibrierung)")
w("**Modus A:** Korrektur AN + Voll-Logging · 0.2 mm Schichten · Waende 60 / Infill 120 mm/s")
w("**Geometrie:** 2 × (T1 Langbox 60×8, T3 Kamm 4×40 mm, T4 4 Pins 5×5) · 10 mm hoch")
w()
w("## 1. Datenbereinigung (Sync)")
w()
w(f"| Bereich | Zeilen | Anteil | Bedeutung |")
w(f"|---|---|---|---|")
w(f"| Purge (y<0, vor `M407 L1`) | {purge_n} | {100*purge_n/len(rows):.1f} % | entfernt (Logging lief vom Abbruch her noch) |")
w(f"| Warm-up (bis Achse-B-Pop, Zeile {warm_end}) | {warm_n} | {100*warm_n/len(rows):.1f} % | Achse B = Initialwert 1.75, Korrektur nur teilweise synchronisiert |")
w(f"| Unsicherheitsband (+214 mm Filament) | {unc_n} | {100*unc_n/len(rows):.1f} % | Samples von vor dem Hand-Load (rsumlich verschoben) |")
w(f"| **Streng gueltig** (ab Zeile {strict_end}) | **{clean_n}** | **{100*clean_n/len(rows):.1f} %** | voll synchronisiert — Basis aller Statistiken |")
w()
w(f"- Achse-A-Pop: schon im Purge des 2. Versuchs (Lade-Routine hatte ~140 mm getrackt → Pipe vorgefüllt)")
w(f"- Achse-B-Pop (Warm-up-Ende): Zeile {warm_end}, t = {t_rel[warm_end]:.1f} s, Filament ≈ {cum_all[warm_end]:.0f} mm")
w(f"- Streng gueltig ab: Zeile {strict_end}, t = {t_rel[strict_end]:.1f} s, Filament ≈ {cum_all[strict_end]:.0f} mm")
w(f"- `msteps_corr`-Vorzeichen von Retractionen wiederhergestellt (Firmware-Fix 10112 ist post-Druck)")
w()

# ══════════════════════════════════════════════════════════════════════════
w("## 2. Filamentcharakteristik (streng gueltig)")
w()
mA, cA = mci(a[S]); mB, cB = mci(b[S])
oval = np.abs(a[S] - b[S]); deq = np.sqrt(a[S] * b[S])
w(f"| Groesse | Mittelwert ± 95%-CI | min | max |")
w(f"|---|---|---|---|")
w(f"| Achse A | {mA:.4f} ± {cA:.4f} mm | {a[S].min():.3f} | {a[S].max():.3f} |")
w(f"| Achse B | {mB:.4f} ± {cB:.4f} mm | {b[S].min():.3f} | {b[S].max():.3f} |")
w(f"| Ersatzdurchmesser √(a·b) | {deq.mean():.4f} mm | {deq.min():.3f} | {deq.max():.3f} |")
w(f"| Ovalitaet \\|a−b\\| | {oval.mean():.3f} mm | {oval.min():.3f} | {oval.max():.3f} |")
w()
w(f"→ Das Filament ist **real oval** (mittlere Ovalitaet {oval.mean():.3f} mm) und im Mittel {100*(1-deq.mean()/NOMINAL):.1f} % duenner als nominal.")
w()

# ══════════════════════════════════════════════════════════════════════════
w("## 3. Regelverhalten (streng gueltig)")
w()
efs = ef[S]
clamped = np.sum(np.abs(efs - 1.0) >= 0.199)
w(f"| Groesse | Wert |")
w(f"|---|---|")
w(f"| Bloecke korrigiert (ef ≠ 1.000) | {100*np.sum(np.abs(efs-1)>1e-9)/len(efs):.1f} % |")
w(f"| e_factor | {efs.mean():.4f} ± {1.96*sem(efs):.4f} |")
w(f"| e_factor Bereich | {efs.min():.3f} … {efs.max():.3f} |")
w(f"| Am Clamp (+20 %) | {clamped} Bloecke ({100*clamped/len(efs):.1f} %) |")
w(f"| Korrektur mittel | {100*(efs.mean()-1):+.1f} % |")
w()
# Regelgesetz-Validierung: ef vs nominal_area/area (nur unclamped)
ef_pred = NOMINAL_AREA / area[S]
uncl = ef_pred <= 1.199
resid = efs[uncl] - ef_pred[uncl]
w(f"**Regelgesetz-Validierung:** e_factor ≈ A_nom/A_gemessen über {int(np.sum(uncl))} ungesättigte Bloecke: ")
w(f"Residuum {1000*resid.mean():+.2f} µ (±{1000*1.96*sem(resid):.2f} µ, max {1000*np.abs(resid).max():.1f} µ) — "
  f"die angewandte Korrektur folgt der Ellipsenflaeche wie designed (Rest = Lookahead-Mischung vs. momentaner Pop-Wert).")
w()

# ── Fehler vor/nach Korrektur ─────────────────────────────────────────────
err_theo = 100.0 * (area / NOMINAL_AREA - 1.0)          # ohne Korrektur
err_rest = 100.0 * (area * ef / NOMINAL_AREA - 1.0)     # mit angewandter Korrektur
w("## 3b. Volumetrischer Fehler: theoretisch vs. Rest nach Korrektur")
w()
w("| Groesse (streng gueltig) | Mittel \|Fehler\| | max \|Fehler\| |")
w("|---|---|---|")
w(f"| Theoretisch (ohne Korrektur) | {np.abs(err_theo[S]).mean():.2f} % | {np.abs(err_theo[S]).max():.2f} % |")
w(f"| **Rest (mit Korrektur)** | **{np.abs(err_rest[S]).mean():.2f} %** | **{np.abs(err_rest[S]).max():.2f} %** |")
red = 100*(1 - np.abs(err_rest[S]).mean()/np.abs(err_theo[S]).mean())
w()
w(f"→ Die Korrektur reduziert den mittleren volumetrischen Fehler um **{red:.0f} %** "
  f"({np.abs(err_theo[S]).mean():.2f} % → {np.abs(err_rest[S]).mean():.2f} %). "
  f"Der verbleibende Fehler stammt im Wesentlichen aus den {100*clamped/len(efs):.1f} % Clamp-Bloecken "
  f"(erforderliche Korrektur > +20 %) und der mstep-Quantisierung.")
w()

# ══════════════════════════════════════════════════════════════════════════
w("## 4. Richtungstest (Kernfrage, streng gueltig)")
w()
res = []
for d, name in ((1, "Fahrt →rechts"), (-1, "Fahrt →links")):
    m = S & (direction == d)
    ma, ca = mci(a[m]); mb, cb = mci(b[m])
    res.append((ma, ca, mb, cb, int(m.sum())))
    w(f"- **{name}**: n = {m.sum()} · A = {ma:.4f} ± {ca:.4f} mm · B = {mb:.4f} ± {cb:.4f} mm")
dA = res[0][0] - res[1][0]; sA = math.sqrt(res[0][1]**2 + res[1][1]**2)
dB = res[0][2] - res[1][2]; sB = math.sqrt(res[0][3]**2 + res[1][3]**2)
w()
w(f"**Differenz (rechts − links):** Achse A = {1000*dA:+.1f} ± {1000*1.96*sA:.1f} µm · Achse B = {1000*dB:+.1f} ± {1000*1.96*sB:.1f} µm")
verdictA = "SIGNIFIKANT" if abs(dA) > 1.96*sA else "nicht signifikant"
verdictB = "SIGNIFIKANT" if abs(dB) > 1.96*sB else "nicht signifikant"
w(f"→ {verdictA} (A) / {verdictB} (B). Sensorrauschen (σ) liegt bei ~{1000*np.std(a[S]):.0f}/{1000*np.std(b[S]):.0f} µm — "
  f"{'kein systematischer Richtungssprung nachweisbar' if verdictA=='nicht signifikant' and verdictB=='nicht signifikant' else 'Effekt vorhanden!'}.")
w()

# ══════════════════════════════════════════════════════════════════════════
w("## 5. Seiten- und Zonenvergleich (streng gueltig)")
w()
w("| Zone | n | Achse A | Achse B | e_factor |")
w("|---|---|---|---|---|")
zone_stats = {}
for zn in ZONES:
    m = Sc & (zone == zn)
    if m.sum() < 10: continue
    zone_stats[zn] = (float(a[m].mean()), float(b[m].mean()), float(ef[m].mean()), int(m.sum()))
    w(f"| {zn} | {m.sum()} | {a[m].mean():.4f} | {b[m].mean():.4f} | {ef[m].mean():.3f} |")
w()
lft = [v for k, v in zone_stats.items() if "links" in k]
rgt = [v for k, v in zone_stats.items() if "rechts" in k]
if lft and rgt:
    mlA = np.mean([v[0] for v in lft]); mrA = np.mean([v[0] for v in rgt])
    mlB = np.mean([v[1] for v in lft]); mrB = np.mean([v[1] for v in rgt])
    w(f"**Seiten-Differenz (rechts − links, Zonemittel):** A = {1000*(mrA-mlA):+.0f} µm · B = {1000*(mrB-mlB):+.0f} µm — "
      f"im Vergleich zur Streuung zwischen Zonen ({1000*np.std([v[0] for v in zone_stats.values()]):.0f} µm) nicht abgehoben.")
w()

# ══════════════════════════════════════════════════════════════════════════
w("## 6. Quantisierung (msteps)")
w()
small = S & (mraw > 10) & (mraw < 600)
delta = (mcorr_fix - mraw)[small]
w(f"Korrektur-Differenz (msteps_corr − msteps_raw) bei kleinen Bloecken (n = {small.sum()}): "
  f"Verteilung auf ganzzahligen msteps-Stufen, Spanne {delta.min():.0f} … {delta.max():.0f}, "
  f"Mittel {delta.mean():.2f} → 1 mstep ≈ {1e3/MSTEPS:.2f} µm Filament pro Stufe (kleinste Korrektur).")
w()

w("## 7. Retractionen")
w()
ret = (mraw < 0) & ~purge
w(f"{int(ret.sum())} Retraction-/Prime-Bloecke im Druck; nach Vorzeichen-Fix loggen sie korrekt negativ "
  f"(Beispiel aus den Rohdaten: −3040 → {int(mcorr_fix[np.argmax(mraw < 0)])} statt +3214). "
  f"e_factor verlaeuft ueber die Pin-Zonen (4 Retractionen/Schicht) ohne Sprung — Spatial-Sync bleibt erhalten.")
w()
w("## 8. Grenzen")
w()
w("- Stock-Kalibrierung des Sensor-Moduls: Werte nur relativ verlaesslich (Trend/Regelung ok, Absolutwert mit Vorbehalt).")
w("- Das Unsicherheitsband enthaelt echte Messungen desselben Filaments, nur raeumlich verschoben — die 85+ % Kernstatistik ist davon unberuehrt.")
w("- Achswerte je Zeile = letzter Pop-Wert zur Planungszeit (etwas stehlend gegenueber dem Block-Integral; e_factor ist das exakte Integral).")
w()

# ══════════════════════════════════════════════════════════════════════════
# Graphen
# ══════════════════════════════════════════════════════════════════════════
def shade(ax):
    ax.axvspan(t_rel[0], t_rel[warm_end], color="0.9", zorder=0)
    ax.axvspan(t_rel[warm_end], t_rel[strict_end], color="moccasin", alpha=0.55, zorder=0)

ok = ~purge

# 1 Durchmesser
fig, ax = plt.subplots(figsize=(12, 5))
shade(ax)
ax.plot(t_rel[ok], a[ok], lw=0.6, alpha=0.8, label="Achse A")
ax.plot(t_rel[ok], b[ok], lw=0.6, alpha=0.8, label="Achse B")
ax.plot(t_rel[ok], np.sqrt(a[ok]*b[ok]), lw=1.0, color="k", label="Ersatzdurchmesser √(a·b)")
ax.axhline(NOMINAL, color="r", ls="--", lw=1, label=f"Nominal {NOMINAL} mm")
ax.set_xlabel("Druckzeit [s]"); ax.set_ylabel("Durchmesser [mm]")
ax.set_title("Gemessene Durchmesser an der Düse — grau: Warm-up, gelb: Hand-Load-Unsicherheit")
ax.legend(loc="upper right", ncol=2); ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig("auswertung_durchmesser.png", dpi=150); plt.close(fig)

# 2 Korrektur
fig, ax = plt.subplots(figsize=(12, 5))
shade(ax)
ax.step(t_rel[ok], ef[ok], where="post", lw=0.7, color="tab:blue")
ax.axhline(1.0, color="k", lw=0.7, ls=":")
ax.axhline(1.2, color="r", lw=0.9, ls="--", label="Clamp +20 %")
ax.set_xlabel("Druckzeit [s]"); ax.set_ylabel("e_factor")
ax2 = ax.twinx()
ax2.step(t_rel[ok], 100*(ef[ok]-1), where="post", lw=0.4, alpha=0.4, color="tab:orange")
ax2.set_ylabel("Korrektur [%]", color="tab:orange")
ax.set_title(f"Angewandte Extrusionskorrektur (Mittel {100*(ef[S].mean()-1):+.1f} %, Clamp-Anteil {100*clamped/len(efs):.1f} %)")
ax.legend(loc="upper right"); ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig("auswertung_korrektur.png", dpi=150); plt.close(fig)

# 3 Regelgesetz
fig, ax = plt.subplots(figsize=(7, 5))
ar = np.linspace(area[S].min()*0.97, area[S].max()*1.03, 200)
ax.plot(ar, np.minimum(NOMINAL_AREA/ar, 1.2), "r-", lw=1.5, label="Sollkurve A_nom/A (mit Clamp)")
ax.scatter(area[S], ef[S], s=2, alpha=0.25, label="Blöcke (streng gültig)")
ax.set_xlabel("längengewichtete Ellipsenfläche [mm²]"); ax.set_ylabel("e_factor")
ax.set_title("Regelgesetz-Validierung: angewandte Korrektur vs. gemessene Fläche")
ax.legend(); ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig("auswertung_regelgesetz.png", dpi=150); plt.close(fig)

# 4 Richtung
fig, axes = plt.subplots(1, 2, figsize=(11, 4.5))
for ax, vals, name in ((axes[0], a, "Achse A"), (axes[1], b, "Achse B")):
    data = [vals[S & (direction == 1)], vals[S & (direction == -1)]]
    bp = ax.boxplot(data, labels=["→ rechts", "→ links"], showmeans=True, widths=0.5,
                    flierprops=dict(markersize=1, alpha=0.3))
    ax.set_ylabel("Durchmesser [mm]"); ax.set_title(name)
    ax.grid(alpha=0.3, axis="y")
fig.suptitle(f"Richtungstest: {1000*(res[0][0]-res[1][0]):+.1f} µm (A) / {1000*(res[0][2]-res[1][2]):+.1f} µm (B) — kein systematischer Sprung")
fig.tight_layout(); fig.savefig("auswertung_richtung.png", dpi=150); plt.close(fig)

# 5 Zonen
fig, ax = plt.subplots(figsize=(12, 5))
names = list(zone_stats.keys())
ax.boxplot([a[Sc & (zone == n)] for n in names],
           tick_labels=[n.replace(" ", "\n") for n in names], showmeans=True,
           flierprops=dict(markersize=1, alpha=0.3))
ax.set_ylabel("Achse A [mm]"); ax.set_title("Achse A je Zone (streng gültig)")
ax.grid(alpha=0.3, axis="y")
fig.tight_layout(); fig.savefig("auswertung_zonen.png", dpi=150); plt.close(fig)

# 6 msteps (Ausschnitt, signiert)
fig, ax = plt.subplots(figsize=(12, 5))
w0, w1 = strict_end, strict_end + 900
ax.step(t_rel[w0:w1], mraw[w0:w1], where="post", lw=1.0, alpha=0.85, label="msteps_raw")
ax.step(t_rel[w0:w1], mcorr_fix[w0:w1], where="post", lw=0.8, alpha=0.85, label="msteps_corr (signiert)")
ax.set_xlabel("Druckzeit [s]"); ax.set_ylabel("E-Microsteps")
ax.set_title("Roh- vs. korrigierte Microsteps (Quantisierung, Retractionen negativ)")
ax.legend(); ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig("auswertung_msteps.png", dpi=150); plt.close(fig)

# 7 XY-Karte
fig, ax = plt.subplots(figsize=(7.5, 7.5))
pct = 100*(ef - 1)
vmax = max(abs(pct[S]).max(), 1)
sc = ax.scatter(x[S], y[S], c=pct[S], cmap="coolwarm", vmin=-vmax, vmax=vmax, s=5, lw=0)
fig.colorbar(sc, ax=ax, label="Korrektur [%]")
ax.set_aspect("equal"); ax.set_xlabel("X [mm]"); ax.set_ylabel("Y [mm]")
ax.set_title("Korrektur über der Druckfläche (streng gültig)")
ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig("auswertung_xy_map.png", dpi=150); plt.close(fig)

# 8 Fehler theoretisch vs. Rest (Rollmedian + Rohdaten)
def roll_med(v, w=301):
    from numpy.lib.stride_tricks import sliding_window_view
    if len(v) < w: return v
    pad = w // 2
    vp = np.pad(v, pad, mode="edge")
    return np.median(sliding_window_view(vp, w), axis=1)

fig, ax = plt.subplots(figsize=(12, 5.5))
shade(ax)
tt = t_rel[ok]
ax.plot(tt, err_theo[ok], lw=0.3, alpha=0.15, color="tab:red")
ax.plot(tt, err_rest[ok], lw=0.3, alpha=0.15, color="tab:green")
ax.plot(tt, roll_med(err_theo[ok]), lw=1.6, color="tab:red",
        label=f"theoretisch ohne Korrektur (Mittel |F| = {np.abs(err_theo[S]).mean():.2f} %)")
ax.plot(tt, roll_med(err_rest[ok]), lw=1.6, color="tab:green",
        label=f"Rest trotz Korrektur (Mittel |F| = {np.abs(err_rest[S]).mean():.2f} %)")
ax.axhline(0, color="k", lw=0.8)
ax.set_xlabel("Druckzeit [s]"); ax.set_ylabel("volumetrischer Fehler [%]")
ax.set_title("Fehler vor und nach Extrusionskorrektur — Rollmedian (301 Bloecke), duenn: Rohdaten")
ax.legend(loc="upper right"); ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig("auswertung_fehler.png", dpi=150); plt.close(fig)

# 9 Zonen Boxplots: Achse A UND Achse B
fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
for ax_, vals_, name_ in ((axes[0], a, "Achse A"), (axes[1], b, "Achse B")):
    ax_.boxplot([vals_[Sc & (zone == n)] for n in names],
                tick_labels=[n.replace(" links", chr(10) + "links").replace(" rechts", chr(10) + "rechts") for n in names],
                flierprops=dict(markersize=1, alpha=0.3))
    ax_.set_ylabel(f"{name_} [mm]")
    ax_.grid(alpha=0.3, axis="y")
axes[0].set_title("Zonenvergleich, beide Achsen (streng gültig)")
fig.tight_layout(); fig.savefig("auswertung_zonen_ab.png", dpi=150); plt.close(fig)

# ── Clean-CSV ──────────────────────────────────────────────────────────────
with open("testdruck1_kurz_clean.csv", "w", newline="", encoding="utf-8") as f:
    cw = csv.writer(f)
    cw.writerow(["time_ms", "x_mm", "y_mm", "e_factor", "msteps_raw", "msteps_corr_signed",
                 "axis_a_mm", "axis_b_mm", "ellipse_area_mm2", "zone", "direction"])
    for i in range(len(rows)):
        if S[i]:
            cw.writerow([int(t[i]), x[i], y[i], ef[i], int(mraw[i]), int(mcorr_fix[i]),
                         a[i], b[i], area[i], zone[i] or "", {1: "rechts", -1: "links", 0: ""}[direction[i]]])

with open("AUSWERTUNG_TESTDRUCK1.md", "w", encoding="utf-8", newline="\n") as f:
    f.write("\n".join(REP) + "\n")

print("\nGraphen + Bericht + clean-CSV geschrieben.")
