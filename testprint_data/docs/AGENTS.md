# Workspace: Dual-Axis Filament Width Sensor for Prusa MK4 (Projektarbeit/paper)

The workspace root is **not** a git repository. It contains two independent git repos
that communicate over I2C in the final system, plus a diff artifact:

- `Prusa-Firmware-Buddy/` — fork of `prusa3d/Prusa-Firmware-Buddy`, branch `3_sensor_module`.
  Fork base: `77255c9c85` (6.3 release line, `version.txt` = 6.3.3); all commits above it are ours.
  `upstream` remote = official repo (added locally for diffing). Full custom diff saved at
  `../firmware_changes_full.diff` (regenerate from the repo:
  `git diff 77255c9c85 HEAD -- . ':!testprint_data'`) and, for reading,
  `../firmware_changes_full_nowhitespace.diff` (`-w` variant — much of planner/temperature churn
  is reformatting). Copies of both for a clone on another machine:
  `Prusa-Firmware-Buddy/testprint_data/docs/`. The files `meine_projektarbeit*.diff` inside the repo/diff are stale
  snapshots: ignore them.
  **`testprint_data/`** (tracked since 2026-12-03, by the user's request, for the duration of
  the development) archives the 2026-11-16 logged test print: raw capture, CSVs, G-code, graphs,
  the paper results, dated snapshots of `AGENTS.md` / `HANDOFF_KETTENREVIEW.md` /
  `RUNBOOK_TESTDRUCK.md`, and a `README.md` explaining the data and why the start of the log is
  not synchronized. Self-contained and removable as a whole (`git rm -r testprint_data`);
  excluded from the diff files; `.gitattributes` keeps the bytes unchanged.
- `sensor-module/` — STM32F446RE Nucleo (mbed OS via PlatformIO, FW 0.7.1 committed / 0.7.0 flashed). Two Hall sensors
  measure filament diameter on 2 perpendicular axes; serves results as an I2C slave.
  Detailed German docs: `sensor-module/TECHNISCHE_DOKUMENTATION_SENSOR_MODULE.md`
  (written for FW 0.6.0 / 10-byte payload — predates the version+CRC frame, see below).

**What the project does:** an external sensor module continuously measures filament diameter
on two orthogonal axes and exposes it over I2C. The MK4 firmware polls it, spatially aligns
each measurement with the filament position at the nozzle, models the cross-section as an
ellipse, and corrects extrusion volumetrically per planner block via a length-weighted
lookahead integral (replacing Marlin's legacy single-axis analog filwidth sensor).

## Hardware & wiring (what is connected)

```
2x Hall sensor SS495A ──PA0 (ADC1_IN0, axis 1)──┐
                  ────PA1 (ADC1_IN1, axis 2)──┤
                                                STM32F446RE (NUCLEO-F446RE, mbed OS)
Cal-Start button ──PB6 (Arduino D10, PullUp)───┤  runs sensor-module firmware
Cal-Next button  ──PA9 (Arduino D8,  PullUp)───┤  LED heartbeat PA5, USB serial 115200
                                                │
                       I2C slave 400 kHz ◄──────┘
                       SDA=PB9, SCL=PB8, addr 0x42 (7-bit) / 0x84 (8-bit)
                                │
                                ▼  (common GND required)
                       Prusa MK4 (XBUDDY board), I2C bus `io_expander2`
                       printer header: SCL = D7, SDA = D8
```

- The two measurement points are **73.8 mm apart along the filament path**
  (`FILWIDTH_SENSOR_SPACING_MM`); sensor 1 sits **14 cm** upstream of the melting chamber
  (`MEASUREMENT_DELAY_CM` → offset 140 mm; sensor 2 offset 213.8 mm). These are physical
  constants of the mounted module — changing them means recalibration, not just a rebuild.
- Sensor module buttons: START (PB6) enters calibration, NEXT (PA9) captures a point.
- Sensor firmware has `TEST_MODE` in `src/main.cpp` that serves a fixed 1.99/1.99 mm payload.

## Sensor module logic (`sensor-module/src/main.cpp`, FW 0.6.0)

Three mbed threads:
1. **Main thread** (~2 ms loop): reads both ADCs with 16× burst oversampling, converts to mm,
   formats the 10-byte payload, copies it into the TX buffer atomically (`__disable_irq` +
   `memcpy`). Also polls calibration buttons.
2. **I2C slave thread** (`osPriorityRealtime`): event-driven; on host read serves the latest
   consistent 10-byte frame. On write failure reinitializes the slave peripheral.
3. **LED thread**: heartbeat only, decoupled from measurement.

Diameter conversion: 3 calibration points per axis (nominals 1.50/1.75/2.00 mm) with
piecewise-linear interpolation. Since FW 0.7.0 the raw ADC value is **clamped to the
calibrated envelope** (outer calibration points) — no extrapolation outside the captured
points any more (filament runout used to produce implausible diameters).
Calibration is RAM-only — lost on power cycle.

Important history: FW 0.5.x had a 64-sample moving average in the module; **removed in 0.6.0**.
All smoothing now happens printer-side via the lookahead integral, so the module delivers
unfiltered per-read values at max temporal resolution.

## I2C protocol contract (both sides must match)

- Address `0x42` 7-bit (`0x84` 8-bit mbed form), 400 kHz, printer polls as master on the
  `io_expander2` bus with `FILWIDTH_SENSOR_POLL_INTERVAL_MS` = 250 ms. **Effective interval is
  ≈328 ms**: the gate is only evaluated inside `service_update()`, which runs once per
  temperature pass (164 ms ADC cycle) → every 2nd pass (measured 2026-12-03 from the echo gaps:
  16 polls per 5.28 s).
- **Frame = 12 bytes** (since FW 0.7.0 / protocol version `0x01`):
  - bytes 0–4: axis 1 diameter — 5 **binary-coded digit values 0–9** (not ASCII) of
    diameter×10000, e.g. 1.75 mm → `1,7,5,0,0` (decoder tolerates ASCII too)
  - bytes 5–9: axis 2, same format
  - byte 10: protocol version byte (`FILWIDTH_SENSOR_PROTOCOL_VERSION` = `0x01`)
  - byte 11: CRC8 (poly 0x07, init 0x00) over bytes 0–10
- Version mismatch or CRC failure = frame rejected → counts as a comm failure (watchdog).
- `FILWIDTH_SENSOR_DIGITS == 5` is static_asserted in filwidth.cpp. Accepted per-axis range
  0.5–3.5 mm; outside = decode failure → warn (rate-limited 3 s) and retry next poll.

## Safety guards (printer side)

- **Margin gate**: an axis reading further than `FILWIDTH_ERROR_MARGIN` (0.6 mm) from
  nominal is rejected per-poll; the previous measurement is held across that stretch
  (no enqueue), so garbage never reaches the queues or `latest_axes_mm`.
- **Ratio clamp**: the applied correction is capped at
  `FILWIDTH_SENSOR_MAX_RATIO_PERCENT` (±20 %) in `sample_to_size_ratio()` and
  `get_averaged_size_ratio()` — a bad frame can no longer produce extreme extrusion.
- **Comm watchdog**: after `FILWIDTH_SENSOR_MAX_CONSECUTIVE_FAILURES` (8, ≈2 s) failed
  polls, `trip_watchdog()` disables correction (falls back to the plain M200 multiplier,
  clears stale queues) and keeps probing at `FILWIDTH_SENSOR_RECOVERY_INTERVAL_MS` (2 s).
  On the first valid frame, `handle_watchdog_recovery()` restores correction only if the
  watchdog had taken it away (an explicit M406 is respected). M405 resets the watchdog.
- `static_assert` in filwidth.cpp enforces that `FILWIDTH_SENSOR_QUEUE_CAPACITY` covers
  the axis-2 in-flight sample count (offset + spacing, binned) — a config change that
  shrinks the queue below what the sensor offsets need fails the build.

## Printer-side control logic (how the firmware integration works)

End-to-end pipeline (function names are the navigation anchors):

1. **Poll trigger** — `temperature.cpp` ISR calls `filwidth.schedule_update()` (sets an
   atomic flag only — never do I2C in ISR context). Main-loop side `filwidth.service_update()`
   performs the actual `update_from_sensor()` I2C transaction (250 ms gate, effectively
   every 2nd 164-ms temperature pass ≈ 328 ms — see protocol section).
2. **Decode + enqueue** — each axis value goes into its own spatial alignment queue
   (`enqueue_sensor_sample`): ring buffer storing (diameter, target_position) where target =
   `filament_position_mm + sensor_offset_mm` (140 / 213.8 mm). At most one sample per 1 mm of
   forward travel (`FILWIDTH_SENSOR_QUEUE_BIN_MM`).
3. **Position tracking** — `filwidth.advance_e(e_move)` (called from `planner.cpp` ~line 1771
   whenever E moves) advances `filament_position_mm` using a **retraction-debt** mechanism:
   reverse moves accumulate debt; forward moves first repay debt before advancing the absolute
   tracker. This prevents retraction/prime pairs from consuming samples. On forward movement it
   also calls `process_ready_samples()`.
   The counted length is the **delivered** filament (`delta_mm.e = de * e_factor * mm_per_mstep`,
   planner.cpp 1447/1448 and 1494, call at 1785) — not the G-code E — so the 140 / 213.8 mm offsets hold
   for any correction factor.
   **`filament_position_mm` is a PLANNER coordinate** (advanced when a block is *planned*), and
   the planner keeps its queue full (`BLOCK_BUFFER_SIZE` 32 → up to 31 blocks planned but not
   yet executed). The sample target `filament_position_mm + offset` therefore refers to filament
   that lies Q = E-content of the planner queue *past* the cross-section actually at the sensor:
   the correction acts Q mm too late along the filament (effective physical delay = configured
   offset + Q; Q ≈ 3.2 mm, P5–P95 2.2–4.1 mm in the test print; it scales with block length,
   31 × block E — tens of mm with long unsegmented moves). Estimated cost in the test print:
   physical residual ≈ 0.9 % vs ≈ 0.3 % self-consistent
   (`scripts/print_analysis/backlog_effekt.py`). **Open (found 2026-12-03, not changed):**
   fix = take the sample's coordinate from the *executed* E (planning position minus the queued
   blocks' E, or a hook in `Planner::discard_current_block()`); pops stay against the planning
   position. Invisible in the FWLOG (self-consistent in planner coordinates).
   **Open (found 2026-12-03, not changed): float32 drift of the tracker.** `filament_position_mm`
   is a `float`, zeroed only in `init()`, and grows by every forward block (filwidth.cpp:647);
   increments below half a float32 ulp are rounded away once the counter is large. Emulated on
   the test-print block sequence (1.87 m): drift per print −0.01 mm (start 0 m), −0.25 mm
   (2 m), −0.55 mm (8 m), +1.4 mm (32 m), +2.5 mm (100 m), −30 mm over 1 kg ≈ 335 m
   (`scripts/print_analysis/float32_drift.py`). Fix direction: accumulate in double or integer
   msteps, or rebase at print start. Negligible for the test print itself (a few metres after
   boot).
   Measured from print data (live sensor echo vs nozzle value along the filament — both in
   planner coordinates; `scripts/print_analysis/delayanalyse.py` + `sensor2_*.py`):
   exact-match estimator 141.13 / 214.75 mm delivered — both ≈ +1.0 mm above the code values,
   which is the pick-up delay of the sampling raster (1 mm bins, effective poll 328 ms;
   modelled +0.8 mm) — and a spacing of 73.62 mm (95 % 73.1–74.2) vs 73.8 configured. The
   cross-correlation estimator (139.8 / 215.3) is curve-shape-biased by up to ±0.7 mm: do not
   quote its spacing of 75.5. In raw G-code mm the same offset reads ~129 / ~196 and drifts over
   the print.
4. **Pop at nozzle** — `process_ready_samples()` / `try_pop_axis_sample()`: a queued sample is
   popped when `filament_position_mm` reaches its stored target — in the planner's cumulative-E
   coordinate that cross-section is at the melt zone (physical caveat: see the planner-lead note
   in step 3). `measured_mm` = √(a·b) (equal-area circle of the
   ellipse, `compute_equivalent_diameter`).
5. **Lookahead integral** — in `Planner::_populate_block` (`planner.cpp` line 1432): for every
   block with E movement, `filwidth.get_averaged_size_ratio(window)` simulates the queue over
   the block and computes the **length-weighted average cross-sectional
   area** (integral, not one instantaneous sample — avoids aliasing on long segments).
   The window is the **delivered** length `e_raw * e_factor` (queue positions are delivered mm);
   since that length depends on the factor being computed, the integral runs **twice** (previous
   block's factor, then the factor just obtained) — since build 10114. Before, the requested
   G-code length was used: mean 0.002 %, max 0.28 % error per block (up to 0.9 % for long
   blocks + thin filament). With correction off, `e_factor` is the plain flow factor and the
   single pass is exact. Spec: `scripts/pipeline_test.py` T20.
6. **Volumetric application** — if `correction_enabled`, `planner.apply_filament_width_sensor(ratio)`
   updates `volumetric_multiplier`/`e_factor` **before** `e_msteps_float = de * e_factor[...]`
   is computed for that block. Ratio is **area-based**: `(nominal_area / avg_area)·100 − 100`.
7. **Logging (streaming, decoupled from correction)** — per planner block (also when
   correction is off), when `logging` is on, one `FilLogEntry` is appended to
   `log_array[log_capacity=280]` (**52 B/entry ≈ 14.2 KB** since build 10113 — adds
   `z_mm`, `block_seq` (session-monotonic, **gaps = dropped entries**), `cum_e_mm`
   (cumulative signed E since M407 L1) and `flags`; was 36 B ≈ 10 KB before;
   analytical minimum would be 200 — bridges one flush interval + host stalls at
   80 % max speed; raised to 280 by choice for headroom): `time_ms, x, y,
   e_factor, msteps_raw (de), msteps_corr (de·e_factor rounded, **sign of de
   preserved** — retractions log negative; fixed 2026-11-16 after the first test
   print logged -3040 → +3214), axis_a_mm, axis_b_mm, ellipse_area, z_mm,
   block_seq, cum_e_mm, flags`. `M407 T1` additionally logs travel blocks
   (de==0 with XY movement; flags bit 0, msteps 0, edge-held axis/area values) —
   **default OFF** (drain analysis on testdruck1: +27 % rows → worst bursts
   ~318/s vs 293/s drain; see `fwlog_viewer/DECISIONS.md`). Logging ends
   automatically at print
   end/abort (`finalize_print()` in marlin_server calls `finish_logging()`), so a
   stopped print can no longer leave the stream running into the next session.
   Flush: batch 48 @ ~6.1 Hz (~293 entries/s drain > worst sustained ~250/s).
   `flush_log()` streams the buffer out **from the main loop** — the planner never
   writes serial; overflow drops are counted and reported as `FWLOG,warn,dropped=N`
   (and leave a `block_seq` gap).
   G-code: `M407 L1` start (clears buffer, prints CSV header), `M407 L0` stop + flush
   remainder, `M407 D` flush remainder manually, `M407 T1/T0` travel-block logging
   off/on (combinable: `M407 L1 T1`), `M407` alone prints current diameter.
   Every data line is prefixed `FWLOG,` for host-side filtering (OctoPrint serial.log).
8. **G-code semantics** — `M405` enable (ends a still-running FWLOG session first, resets the
   poll state — only if the sensor was disabled before —, restores correction).
   **M405 does NOT reset `filament_position_mm` or the alignment queues**; only `init()` at
   boot does (`filwidth.h:206–210`, `filwidth.cpp:335–350`). The earlier note "the M405 sent
   between the two test-print attempts was swallowed" is unproven and moot: an executed M405
   would not have zeroed the tracker either (see `testprint_data/README.md`, section 4);
   `M406` disable **correction only** (measuring/logging continue); `M406 S0` full disable;
   `M404 W<mm>` set nominal (refreshes `nominal_area` via `set_nominal_mm`).

GUI: `MI_FILWIDTH_ENABLE` — on/off switch (slider icon) at the top of the Sensor Info
menu, routes through `M405`/`M406 S0` via the gcode queue. Below it six live readouts
(`MItem_tools.cpp`): equivalent diameter and ovality |a−b| (vs nominal and vs average),
each "at sensor" (newest queued) and "at nozzle" (latest popped).

Test tooling: `scripts/segment_gcode.py` (v1.3.1) — PrusaSlicer post-processor that splits long
G0/G1 moves (default ≤25 mm, guard: ≥1 mm filament per segment) so corrections apply more often,
and auto-injects the logging G-code sequence (`M407 L1` … `M406` … `M407 L0`/`M407 D`) around
the first N print lines (`--sensor-lines 1000000` = whole print, stop sequence at EOF; only the
code part before `;` is parsed, params case-insensitive). `scripts/test_segment_gcode.py` — 71
host-side checks of the segmenter (all four modal modes, G92, guards, injection placement, CLI).
`scripts/fwlog_capture.py` — live USB-serial FWLOG capture (`--list`, `--send`, `--filter-only`)
into raw log + progressive CSV; `scripts/fwlog_graph.py` — renders 5 PNGs from the captured CSV
(diameters, e_factor correction, msteps quantization, ellipse area, XY correction map). Print
session data goes to `testprint_sessions/` (git-ignored; only the data lives there — the
analysis scripts are in `scripts/print_analysis/`, see their README; run them from the data
folder). `scripts/pipeline_test.py` — host-side equivalence/regression test of the whole The 2026-11-16 test print is additionally archived, tracked, in `testprint_data/` — copy it out before running scripts there.
pipeline (sensor payload → CRC → decode → queues → lookahead integral → planner sensor block)
with a float32 model of old vs. current behaviour, 60 checks (T20 = two-step lookahead window).
The copy `pipeline_test.py` in the workspace root is a stale 41-check version: ignore it.
**`../RUNBOOK_TESTDRUCK.md`** — German step-by-step runbook for a logged test print
(CAD model → slicing with post-processor → USB capture → graphs).

## Exact change list vs fork base (`77255c9c85`)

| File | What changed |
|---|---|
| `lib/Marlin/Marlin/src/feature/filwidth.{h,cpp}` | Complete rewrite: I2C polling (atomic flag handoff), dual-axis spatial queues with per-sensor offsets, retraction debt, ellipse model + equivalent diameter, lookahead integral, logging array, `correction_enabled` split, margin gate, ratio clamp, comm watchdog. The legacy analog path (delay ring, ADC accumulate) has been **removed entirely** — the I2C sensor module is the only supported implementation. |
| `lib/Marlin/Marlin/src/gcode/feature/filwidth/M404-M407.cpp` | New M406/M407 semantics (correction vs full disable; logging start/stop/dump). |
| `lib/Marlin/Marlin/src/module/planner.cpp` / `.h` | `_populate_block`: lookahead ratio (since 10114 integrated **twice** over the *delivered* block length `e_raw * e_factor`) + `apply_filament_width_sensor` (now float) + log capture before e-steps computed; `advance_e(delta_mm.e)` hook in buffering path. Rest is reformatting. |
| `lib/Marlin/Marlin/src/module/temperature.cpp` | `schedule_update()` in ISR, `service_update()` in main-loop path; all legacy analog filwidth calls removed. Includes applied "J23" heated-bed fix. Mostly reformatting otherwise. |
| `include/marlin/Configuration_MK4_adv.h` | Enables `FILAMENT_WIDTH_SENSOR` + `FILWIDTH_SENSOR_USE_I2C` and the whole config block (address, spacing, timing, ranges). |
| `lib/AddMarlin.cmake` | Registers `filwidth.cpp` and `M404-M407.cpp` (Buddy does NOT glob Marlin sources — new Marlin files must be added here). |
| `lib/Marlin/Marlin/src/pins/stm32/pins_BUDDY_2209_02.h` | Placeholder `FILWIDTH_PIN` (TEMP_0) so XBUDDY builds; real data comes via I2C. |
| `src/device/stm32f4/peripherals.cpp` | Upstream bug fix: I2C bus-deadlock recovery now drives SDA **high** (was RESET) for the STOP condition. |
| `src/gui/MItem_tools.{cpp,hpp}`, `src/gui/screen_menu_sensor_info.hpp` | Six sensor/ovality readout items added to Sensor Info screen. |
| `scripts/segment_gcode.py` (new) | G-code splitter + logging injector (see above). |
| `scripts/print_analysis/` (new, committed 2026-12-03; local-only before) | Host-side evaluation and analyses of the logged test print, run from the data folder: report/graphs/clean CSV, sensor→nozzle delay, estimator calibration, sampling-raster model, lookahead simulation, planner-lead effect, float32 drift (see `scripts/print_analysis/README.md`). |
| `utils/bootstrap.py`, `utils/build.py`, `utils/simulator/simulator.py` | Windows-friendly bootstrap: auto-create/switch `.venv`, self-install `requests`. |
| `version.txt` | Set to 6.3.3 (custom build marker). |
| `meine_projektarbeit*.diff` (committed) | Stale snapshots of the project diff — NOT current state, ignore. |

## Build commands

### Prusa-Firmware-Buddy (Windows Git Bash — use `python`, there is no `python3`)

```
python utils/build.py --preset mk4 --build-type release   # binaries in build/products/
```

- Script auto-creates/switches into `.venv` (our bootstrap.py change); opt out with
  `BUDDY_NO_VIRTUALENV=1`.
- The RAM-constrained target is the **mk4 release + bootloader** build.
  `FilamentWidthSensor::log_capacity` (filwidth.h, currently **280** × 52 B ≈ 14.2 KiB since
  build 10113; was 280 × 36 B = 10.1 KB in 10105,
  sized from the 80 %-max-speed analysis above). Historical: 4000/2500/1000×24 B caused
  heap errors; 650×36 B still crashed at boot **with PrusaConnect configured**
  (TLS boot path exhausts the remaining heap → BSOD heap.cpp:41 + connectTask stack
  overflow in mbedtls ctr_drbg_reseed, observed on 6.3.3-SENS1+10101).
  **PrusaConnect is therefore disabled by default** (`CONNECT=NO` in ProjectOptions.cmake,
  commit 27d4860); WUI/PrusaLink stays ON because WUI=NO does not build for the MK4
  (unguarded netdev.h/wui_api.h/wui.h includes, see comment in ProjectOptions.cmake).
  RAM of 6.3.3-SENS1+10104 vs crashed +10101: bss 190,748 → 164,888 (−25.9 KB),
  SRAM heap tail ~60 KB → ~78 KB, CCM 59.4 → 49.9 KB.

### sensor-module

```
pio run                       # env nucleo_f446re (release)
pio run -e nucleo_f446re_dbg  # debug env with I2C instrumentation flags
pio run -t upload             # flash via on-board ST-LINK
pio device monitor            # 115200 baud, DTR/RTS off (set in platformio.ini)
```

## Rules & gotchas

- **No I2C in ISR context** — ISR only sets the atomic flag; the transaction runs from the
  main loop.
- The **legacy analog filwidth path is gone** (delay ring, ADC accumulation, `USE_I2C` guards
  all removed) — do not reintroduce it. The `FILWIDTH_PIN` placeholder in
  `pins_BUDDY_2209_02.h` must stay: Marlin's `SanityCheck.h` errors out on
  `FILAMENT_WIDTH_SENSOR` without it, even though the pin is never read.
- Spatial sync is **position-based, not time-based**: samples pop exactly when their filament
  position reaches the nozzle; retraction debt stops retractions from consuming samples.
- Sensor-module calibration is RAM-only (lost on reset); conversion is clamped to the
  calibrated envelope since FW 0.7.0 (see "Sensor module logic").
- Calibration defaults in `main.cpp` (`7/532/1119` ↔ `1.47/1.68/1.99 mm`) are from the
  author's physical rig — expect different raw values on a rebuilt sensor mount.
- Changing payload format (digits, address, range) requires coordinated changes in **both**
  repos (`FILWIDTH_SENSOR_*` config vs `format_sensor_data_fixed`/`SENSOR_I2C_ADDRESS`).
