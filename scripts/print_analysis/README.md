# print_analysis — host-side analyses of the logged filament-width-sensor test print

All scripts are **run from the test-print data folder** (the one that holds
`testdruck1_kurz_fwlog.csv` / `testdruck1_kurz_raw.log`). Every path inside the
scripts is relative to the working directory. The data of the 2026-11-16 test
print is archived in the repository (`testprint_data/`, with its own README
explaining the files, the format and why the start of the log is not
synchronized); copy it out first so the archive stays unchanged, e.g.

```
cp -r testprint_data/testdruck1 /tmp/testdruck1 && cd /tmp/testdruck1
python <repo>/scripts/print_analysis/delayanalyse.py
```

In the original workspace the same data also lives in the git-ignored capture
folder `Prusa-Firmware-Buddy/testprint_sessions/testdruck1/` (run from there with
`../../scripts/print_analysis/<script>.py`).

`delayanalyse.py` is also the shared module (`load`, `steps_of`, `firmware_pos`,
`Signals`) for the other delay scripts.

| Script | Purpose |
|---|---|
| `auswertung.py` | Evaluation of the test print (2026-11-17): phase split, diameters, correction, control law, direction, zones, XY map; writes `auswertung_*.png`, `AUSWERTUNG_TESTDRUCK1.md`, `testdruck1_kurz_clean.csv` |
| `fehler_roh.py` | Volumetric error before/after correction, unsmoothed (`auswertung_fehler_roh.png`) |
| `delayanalyse.py` | Sensor→nozzle delay from print data: live `FilWidth RX` echo vs FWLOG nozzle value along the filament (cross-correlation) |
| `delayanalyse_robustheit.py` | Robustness of that cross-correlation (bin size, detrend, anchor, halves, feed speed) — the correlation estimator turned out to be curve-shape biased, see `sensor2_kalibrierung.py` |
| `delay_takt.py` | Echo cadence (effective poll interval) and output-buffer check from the FWLOG time stamps |
| `sensor2_kalibrierung.py` | Calibration of both estimators with synthetic signals of known shift |
| `sensor2_gegenprobe.py` | First cross-checks: synthetic signals + exact-match quota on real data |
| `sensor2_bootstrap.py` | Exact-match estimator with bootstrap over the measurement points (the numbers to quote) |
| `sensor2_rastermodell.py` | Model of the firmware sampling chain: offset the sampling raster forces on the measurement |
| `lookahead_sim.py` | Lookahead window simulation: requested vs delivered block length, one- vs two-step integration |
| `backlog_effekt.py` | Planner-queue lead (E planned but not executed) and its effect on the residual volumetric error |
| `float32_drift.py` | Drift of the float32 `filament_position_mm` tracker versus filament fed since boot |

The FW 10105 log used here has 9 columns (`time_ms,x,y,e_factor,msteps_raw,msteps_corr,
axis_a,axis_b,ellipse_area`, see the CSV header; `msteps_corr` is unsigned there, the sign
is taken from `msteps_raw`). In the raw log every row carries the `FWLOG` prefix, i.e. 10
comma fields. FW 10113+ logs have 13 columns and signed `msteps_corr`.
