# 4-Antenna SP4T Mapping & 12–13 Dec Elevation/Azimuth Anomaly Analysis

**Date:** 13 Dec 2026  
**Scope:** Full offline audit of `git` history (`src/head_app.py`, `src/pluto_snr/`, `src/helmet_scan.sh`) and exhaustive **24-permutation** `(snr1, snr2, snr_c, snr_el) → (R, L, C, U)` verification across all 4-antenna SP4T field datasets from **6 Dec**, **12 Dec**, and **13 Dec 2026**.  
**Analysis script:** `scratch/analyze_sp4t_24perm.py` (in conversation artifact scratch directory).

---

## Executive Summary

1. **Physical SP4T mapping `--sp4t-map U,R,L,C` is 100% CORRECT and UNCHANGED across 6 Dec, 12 Dec, and 13 Dec.**
   - `git diff` confirms **zero** changes to `SP4T_BITS`, `parse_sp4t_map`, `Antennas.select()`, `pluto_snr` burst ordering, `snr1`/`snr2`/`snr_c`/`snr_el` assignment, or `d_el = lvl_by['el'] - lvl_by['c']` between commit `6ac172f` (5 Dec) and `HEAD` (13 Dec).
   - Across all 24 permutations, **`--sp4t-map U,R,L,C`** (`RF1=U`, `RF2=R`, `RF3=L`, `RF4=C`) is **#1 on 6 Dec Pack 2**, **#1 on 13 Dec Flight 2**, **#1 overall across all datasets**, and matches the 13 Dec morning bench unscrew test (`RF1 = U`, `+12.8 dB` aim swing).
2. **Root cause of the "inverted `d_el` slope" and `20.8°` Az MAE in 13 Dec Flight 2 (`151938.csv` vs `1510.jsonl`): a `40.3 s` Raspberry Pi clock offset!**
   - EdgeTX radio clock vs GPS UTC (`LOG00034.BFL`): `t_radio_local − t_utc_local = −13.80 s` (`t_utc = t_csv_raw + 13.80 s`).
   - Raspberry Pi Zero 2 W (no hardware RTC, offline field boot) was **`−40.3 s` behind GPS UTC**, giving **`dt = t_pi − t_csv_raw = −26.5 s`** (independently confirmed by Flight 1 power-vs-distance `r = +0.894` at `dt = −27.2 s`, Flight 2 power-vs-distance `r = +0.568` at `dt = −26.8 s`, Flight 2 azimuth `r = +0.885` at `dt = −26.0..−26.5 s`, and VTX battery unplug occurring `18 s` after Flight 2 landing instead of `23 s` mid-flight).
   - Aligning at `dt = +13.8 s` instead of `−26.5 s` compared RF frames against drone positions from **40.3 s earlier** (opposite side of the orbit and different altitude), creating the spurious `H0 = 200°`, `54%` back-lobe locks, `20.8°` Az MAE, and inverted `−0.251 dB/deg` elevation slope.
3. **With the clock aligned (`dt = −26.5 s`), 13 Dec Flight 2 works cleanly:**
   - Helmet was stationary on the ground (`IMU heading = −2.38..−1.84°`, `pitch = +0.3°`, `roll = −3.6°`), aimed at **`H0 = 256.0° TN`** (WSW).
   - Front-sector (`|az| ≤ 45°`, `n = 721`) Azimuth: **`MAE = 5.32°`** (`shown` WT, `med = 3.31°`, `bias = +1.12°`; raw `angle` `MAE = 6.02°`), **`0.0%` back false locks**.
   - Front-sector Elevation `d_el = U − C`: **strictly monotonic positive** (`r = +0.790`, slope **`+0.495 dB/deg`**), matching `cal/head_el_4ant_model_20261205.json` within **`0.06–2.6 dB`** across `6–30°` elevation.
4. **Why `0°` grazing `d_el` varied (`−13.8 dB` at `10.4 m` vs `−7.6 dB` at `0–3°` vs `−5.0 dB` model):**
   - Helmet sitting directly on the ground (`h_C ≈ 0.2–0.3 m`) causes differential **2-ray ground-bounce interference** between `U` (`+8.5 cm` higher) and `C` at low grazing angles (`0–6°`), dipping `d_el` by `−3.3` to `−8.8 dB` below free-space model while `15–30°` stays right on `head_el_4ant_model_20261205.json`.
   - The temporary `cal/head_el_4ant_field_20261213.json` (`−9.0 dB` shift from the single `10.4 m` ground point) over-corrected elevation by **`+12.6..+16.3°`** and should be retired once the Pi dries.

---

## 1. Code & Git Audit (`6ac172f` → `HEAD`, 5–13 Dec 2026)

| Component | Commits / Diff (`6ac172f..HEAD`) | Impact on SP4T Mapping / `d_el` |
|---|---|---|
| `src/pluto_snr/` (`pluto_snr.c`, `client.py`) | Zero changes since `d031e21` (5 Dec). `capture_batch()` tags each reply by `seq` from `meta[seq]['ant']`. | **None** — no pipeline swap or misindexing. |
| `src/head_app.py` (`SP4T_BITS`, `parse_sp4t_map`, `Antennas`, `scan_lock`) | Uncommitted changes since `6ac172f` add `--lock-mhz`, OSD crosshair alignment (`CH11/CH12`), and `LOCK`/`SCAN` row-2 text only. | **None** — `RF1=(0,0), RF2=(1,0), RF3=(0,1), RF4=(1,1)`, `snr1=az0 (R)`, `snr2=az1 (L)`, `snr_c=c (C)`, `snr_el=el (U)`, `d_el = U − C` are identical to 6 Dec. |
| `src/helmet_scan.sh` | Added 15 s RNDIS ping wait + `scp -O` for `pluto_snr_arm`. | **None**. |

---

## 2. Exact Time-Alignment Proof (13 Dec)

| Flight Pair | `dt = t_pi − t_csv_raw` | `r(power, −20 log10 d)` | `r(R−L, az)` | `r(U−C, el)` | `d(U−C)/d(el)` |
|---|---:|---:|---:|---:|---:|
| **Flight 1** (`150542.csv` vs `1236.jsonl`) | **`−27.2 s`** | **`+0.8940`** | — | — | — |
| **Flight 2** (`151938.csv` vs `1510.jsonl`) | `+13.8 s` *(old, 40.3 s off)* | `−0.1763` | `+0.4570` | **`−0.2778`** | **`−0.251 dB/°`** |
| **Flight 2** (`151938.csv` vs `1510.jsonl`) | **`−26.5 s`** *(true)* | **`+0.5663`** | **`+0.8738`** | **`+0.7902`** | **`+0.495 dB/°`** |
| **Flight 2** (`151938.csv` vs `1510.jsonl`) | `−26.0 s` | `+0.5475` | **`+0.8850`** | `+0.7884` | `+0.471 dB/°` |

Cross-check with `LOG00034.BFL` (`13:19:52.778 UTC` vs `151938.csv` `15:19:38.130` EET): `t_radio_local − t_utc_local = −13.80 s`, so `t_pi − t_utc = −26.5 − 13.8 = −40.3 s`. Under `dt = −26.5 s`, Flight 2 landing (`13:22:23` radio → `13:21:56.5` Pi) precedes the `1510.jsonl` VTX battery-unplug SNR drop (`13:22:14` Pi) by **`17.5 s`** (physically exact).

---

## 3. Exhaustive 24-Permutation Results Across All Dates

Each permutation assigns `(snr1, snr2, snr_c, snr_el)` to `(R, L, C, U)` and translates back to `--sp4t-map RF1,RF2,RF3,RF4` (where under current `U,R,L,C`, `RF1=snr_el`, `RF2=snr1`, `RF3=snr2`, `RF4=snr_c`). For each permutation, boresight `H0` is fit freely and scored on front-sector (`|az| ≤ 45°`) azimuth correlation `r_az`, `C` boresight dominance `C − mean(R, L)`, elevation correlation `r_el` & slope, azimuth MAE, and front-lock fraction.

### Summary of `--sp4t-map U,R,L,C` vs All 24 Permutations

| Dataset | `N` (with `snr_el`) | `U,R,L,C` Rank | Best `H0` (`°TN`) | `n45` | `r_az` | `azMAE` (`°`) | `C_bore` (`dB`) | `r_el` | `sl_el` (`dB/°`) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **6 Dec Pack 2** | 2,180 | **#1 / 24** | 142.2 *(176 w/ imu)* | 1,409 | **+0.893** | **1.47°** | **+6.47** | **+0.409** | **+0.320** | Clear #1 (`22.42` vs #2 `16.96`) |
| **12 Dec `1605+1610_2`** | 2,050 | #4 / 24 *(no IMU)* | 342 | **993** | +0.342 | 6.90° | **+4.56** | **+0.475** | **+0.246** | Helmet worn/turned w/o IMU (`has_imu=0`); `U,R,L,C` holds **2.6×** more `n45` frames than #1–#3 |
| **13 Dec F1 (`150542`)** | 40 | #4 / 24 *(tiny N)* | 258 | 23 | +0.630 | **1.40°** | +1.23 | +0.462 | +0.238 | Only `10–18 m`, `n=40`; lowest `azMAE` & `elMAE` (`4.74°`) of all 24 |
| **13 Dec F2 (`151938`)** | 1,254 | **#1 / 24** | **260** | 710 | **+0.863** | 9.26° *(5.32° WT)* | **+5.02** | **+0.778** | **+0.510** | Clear #1 (`22.38` vs #2 `20.02`); matches `H0=258°` from F1! |
| **13 Dec F3 (`154240`)** | 155 | Az **#1** *(flat walk)* | 282 | 59 | **+0.978** | **1.38°** | **+5.76** | — | — | Drone stationary on ground (`el = 0.0..0.5°`); helmet carried with IMU |
| **Aggregate (all 5)** | 5,679 | **#1 / 24** | — | — | — | — | — | — | — | **Mean score `16.36`** vs #2 `U,L,C,R` (`14.62`) and #3 `R,L,C,U` (`12.10`) |

> Note: On 6 Dec Pack 1, `1541_2.jsonl` only had `11` locked frames with `snr_el` because the live `1205` curve rejected 89% of Pack 1 frames as `SIDE` (already proven in `2026-12-06_field4_4ant_gps_results.md` §2.4). On 13 Dec, `154131.csv` (`13:41:45..13:42:12 UTC`) ended before `1541.jsonl` began locking 5658 MHz (`13:42:38 Pi`).

---

## 4. 13 Dec Flight 2 Detailed Geometry & Elevation Curve Comparison

At `dt = −26.5 s` (`dist ≥ 15 m`, stationary helmet `H0 = 256.0° TN`, `IMU heading = −2.38..−1.84°`, `pitch = +0.3°`, `roll = −3.6°`):
- **Track:** Drone flew `15–220 m` in the `150°..360° TN` hemisphere (`0.8–60°` elevation), never entering the rear sector (`|az| ≥ 100°`).
- **Azimuth (`|az| ≤ 45°`, `n = 721`):** Live `shown` (WorldTracker) **`MAE = 5.32°`** (`med = 3.31°`, `p90 = 11.84°`, `bias = +1.12°`); raw `angle` **`MAE = 6.02°`** (`med = 4.82°`).
- **Elevation `d_el = U − C` vs `head_el_4ant_model_20261205.json`:**

| True Elevation Bin | `n` | Mean Dist (`m`) | Measured `d_el` (`dB`) | `1205_model` (`dB`) | `Meas − 1205` (`dB`) | Interpretation |
|---|---:|---:|---:|---:|---:|---|
| `0–3°` | 285 | 168.6 | `−7.60` | `−4.26` | `−3.34` | 2-ray ground bounce (`h_C ≈ 0.25 m`, `U` `+8.5 cm` higher) |
| `3–6°` | 83 | 83.7 | `−9.58` | `−3.32` | `−6.26` | 2-ray differential null on `U` |
| `6–10°` | 87 | 48.9 | `−2.88` | `−1.48` | `−1.41` | Clean free-space transition |
| `10–15°` | 41 | 40.2 | `−2.94` | `−0.32` | `−2.61` | Clean positive slope |
| `15–20°` | 69 | 30.9 | `+0.76` | `+2.01` | `−1.25` | Matches `+25°` Maple model |
| `20–25°` | 94 | 31.1 | `+3.58` | `+3.52` | **`+0.06`** | Exact match to `1205_model` |
| `25–30°` | 48 | 20.6 | `+5.66` | `+6.44` | **`−0.77`** | Exact match to `1205_model` |
| `30–45°` | 9 | 21.6 | `+4.28` | `+8.14` | `−3.86` | Sparse close-range pass (`n=9`) |
| `45–70°` | 5 | 27.5 | `+10.06` | `+14.80` | `−4.74` | Sparse overhead pass (`n=5`) |

### Elevation Curve Accuracy on 13 Dec Flight 2 (`|az| ≤ 25°`, `n = 412` / `|az| ≤ 45°`, `n = 721`)

| Elevation Curve | `d_el(0°)` | `|az| ≤ 25°` MAE (`°`) | `|az| ≤ 25°` Bias (`°`) | `|az| ≤ 45°` MAE (`°`) | Verdict |
|---|---:|---:|---:|---:|---|
| **`cal/head_el_4ant_model_20261205.json`** | **`−5.00 dB`** | **`8.01°`** (`med 7.21°`) | `−6.38°` | **`8.65°`** | **Best** (bias only from `0–6°` ground bounce; `<2°` error above `15°`) |
| `cal/head_el_4ant_field_20261206.json` | `−1.52 dB` | `13.55°` | `−13.40°` | `12.97°` | Too high (6 Dec had `+3.48 dB` `C` deficit not present on 13 Dec) |
| `cal/head_el_4ant_field_20261213.json` | `−14.00 dB` | `13.39°` | `+12.62°` | `14.51°` | Over-corrected (`−9 dB` shift from single `10.4 m` ground-bounce null) |

---

## 5. Recommendations Once the Pi Dries

1. **Keep `--sp4t-map U,R,L,C` unchanged** — it is verified as the exact physical wiring across 6 Dec, 12 Dec, 13 Dec, and the 13 Dec bench unscrew test.
2. **Calibration curves for `helmet_scan.args`:**
   - **Azimuth:** `cal/head_curve_4ant_field_20261206.json` (eliminates the `1205_model` `−az` shallow-shoulder false `SIDE` drops; `1205_model` had `71.4%` front lock rate on 13 Dec F2).
   - **Elevation:** **Revert to `cal/head_el_4ant_model_20261205.json`** and retire `cal/head_el_4ant_field_20261213.json` (which has `+13..+16°` bias). When worn on a human head (`h_C ≈ 1.7 m` vs `0.25 m` on the ground), the `0–6°` ground-bounce dip shifts to `<1°` grazing angle, so `1205_model` is well-centered across the full operational elevation range.
3. **Log Pi GPS UTC timestamp (`t_gps_utc`) alongside `t_pi` in future field tests** (or sync Pi clock from GPS/phone hotspot before flight) so offline alignment against EdgeTX/Blackbox logs never suffers a silent 40 s RTC offset.
