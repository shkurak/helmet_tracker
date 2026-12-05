# Pluto-Side C/NEON DSP, 4-Antenna Inverted-T & Offline Simulator Findings (4–5 Dec 2026)

Summary of bench measurements, RF/DSP root-cause analysis, and Phase 1 / 2 / 3A / 3B simulation results for upgrading the fixed helmet from 3 antennas + USB IQ transfers to **4 Maple 14 dBi patches (Inverted-T) + HMC7992 SP4T + PlutoSky R2 local C/NEON DSP (`pluto_snr`) + 200 Hz BMI160 SO(3) world-frame fusion**.

---

## 1. Live PlutoSky R2 `pluto_snr` Benchmarks (4 Dec 2026)

**Setup:** PlutoSky R2 (Zynq-7020, dual Cortex-A9 with `maxcpus=2` persisted in U-Boot env), externally powered via `DEBUG` USB-C, connected over USB RNDIS (`192.168.2.1:5800`), running `src/pluto_snr/pluto_snr_arm` (`nfft=512`, 2-core pipelined: Core 0 DMA + immediate `CMD_DMA_DONE` UDP ACK so the Pi flips HMC7992 GPIO while Core 1 runs NEON DSP in parallel). Measured via `src/pluto_snr/bench_udp.py --client-bench`:

| Workload | Captures | Median | p90 | Update Rate | vs. Legacy USB `iio_readdev` |
|---|---|---|---|---|---|
| 3-ant FPV Offset-LO (`1 ms × 3` median) | 9 | **29.05 ms** | 29.13 ms | **34.4 Hz** | ~5–6× faster, zero USB IQ traffic |
| 4-ant FPV Offset-LO (`1 ms × 3` median) | 12 | **38.08 ms** | 38.20 ms | **26.3 Hz** | ~4–5× faster, full 4-ant + elevation |
| 4-ant FPV (`1 ms × 2`) | 8 | **25.93 ms** | 26.09 ms | **38.6 Hz** | — |
| 4-ant Mavic O3 CP (`12 ms × 1`) | 4 | **122.27 ms** | 122.63 ms | **8.2 Hz** | ~3–4× faster |
| Full 5.8 GHz blind sweep (`CMD_SPEC`, 18 steps, 12 ms) | 36 (2-ant) / 54 (3-ant) | **1.67 s** / **2.32 s** | — | — | **~7–10× faster** than ~17 s USB |

---

## 2. Root Cause & Fix for FPV Picture-Brightness Power Fluctuations

Earlier analysis (`experiments/fade_2026-11-27/README.md`) saw ~1 dB FPV band-power fluctuation at the 20 ms PAL field rate (`0.45 dB` median / `1.12 dB` p90 fake `dDB` error). Re-examining `captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8` and `captures/false_fpv_2026-11-25/a8_ref/raw_first4.npz` revealed two distinct causes:

1. **~85–90% of the fluctuation was self-inflicted by the `±0.3 MHz` DC notch at zero-IF (`LO = fc`):**
   - Ideal FM is constant-envelope; brightness shifts carrier frequency rather than total RF power.
   - At zero-IF, mid-grey video sweeps the FM carrier across `0 Hz`, where energy vanishes into the excluded `< 0.3 MHz` DC hole.
   - Without the DC hole through the carrier, `A8` FPV total power is flat to **`±0.05 dB`** (`23.2–23.3 dB`).
2. **Remaining spikes on `A8` were co-channel 0.5 ms bursts every 5.0 ms** (`+1.3` to `+3.4 dB`).

### Fix Implemented (`CMD_FPV_OFF = 7` & `CMD_FPV_OFF_NEG = 8`, default `--fpv-lo-offset 4.0`, `--lock-reps 3`)
- **Adaptive Offset-LO tuning (`LO = fc ± 4.0 MHz`):** Places the FPV carrier at `∓4.0 MHz`, completely clear of Pluto's DC spike:
  - `+4.0 MHz` (`CMD_FPV_OFF`): signal `[−8.5, +0.5] MHz` (minus `|f| < 0.12 MHz`), noise `[+3.5, +9.0] MHz`.
  - `−4.0 MHz` (`CMD_FPV_OFF_NEG`): exact mirror — signal `[−0.5, +8.5] MHz` (minus `|f| < 0.12 MHz`), noise `[−9.0, −3.5] MHz`.
  - `LoSideSelector` (`src/head_app.py`) automatically flips LO away from a strong upper/lower adjacent interferer (`±6..16 MHz`), placing it outside the AD9363 18 MHz baseband LPF and noise window.
- **Interleaved `1 ms × 3` median across ports + shared `min(noise_db)` floor (`summarize_lock_burst`):** Rejects 0.5–1 ms bursts while keeping 4-ant lock at `26.3 Hz`, and makes `d_rc`/`d_lc`/`d_el` immune to per-antenna `noise_db` pollution from AD9363 I/Q images or adjacent pilots.
- **Measured error reduction (offline real captures, median / p90 `dDB` error):**
  - `E3` FPV video: `0.288 / 0.452 dB` → **`0.010 / 0.031 dB`** (~15–30× reduction).
  - `A8` FPV + 5 ms bursts: `0.315 / 0.803 dB` → **`0.036 / 0.210 dB`**.
  - Preserves the full **~6 dB weak-signal sensitivity advantage** of wideband power over HSync detection.

### Edge Cases Verified in Simulation (`sim/sweeps.py --only offset` & `near_far_lna_desense`)
- **VTX / `band_scan` frequency drift (`−2..+1 MHz`):** Offset-LO `+4 MHz` beats zero-IF at every drift (`3.0–3.4° / 7.0–7.4°` vs `3.4–3.9° / 7.7–8.1°`), even through the AD9363 18 MHz analog baseband filter skirt.
- **Crowded `+10 MHz` equal-power adjacent pilot:** After fixing per-antenna `noise_db` subtraction (`summarize_lock_burst`), Offset-LO `+4 MHz` improved from `5.0 / 15.9°` EMA to **`2.3 / 6.6°` EMA** (`2.7 / 7.2°` raw) — now beating zero-IF (`2.5 / 8.1°` EMA) across **every** drift and adjacent channel (`+10, +15, +20, +37, −10, −15 MHz`).
- **Near-far `1 W` friendly 15 m away (`+20 dB` louder) at `+12 MHz` & `+20 MHz`:** With adaptive `LoSideSelector` + `CMD_FPV_OFF_NEG`, `+20 MHz` holds **`1.6 / 5.7°` (`93%` lock)** and `+12 MHz` improved from `8.2 / 16.5°` (`9%` lock, gain `16 dB`) to **`2.2 / 5.6°` (`99%` lock, gain `46..56 dB`)**.

---

## 3. Inverted-T 4-Antenna Geometry Findings (for `mount/helmet_t_mount.scad`)

Evaluated in `sim/sweeps.py --only geometry` using both the symmetric Maple 14 dBi pattern and the real 2D measured helmet grid (`cal/head_grid_20261126_0921.json` + wide-angle `cal/df_pattern_20261024_1406.json`), on a 500 m, 35 m/s (126 km/h) cross-FOV flyby (`16 dB` SNR, Rician `K = 6 dB`, 30° drone banking):

| Splay (`L/R`) | `U` Tilt | `cal4` FOV (2D Grid) | Raw `−25..+25°` | EMA `−40..+40°` | El (`\|az\| ≤ 15°`) |
|---|---|---|---|---|---|
| `±20°` | `+25°` | `−57..+43°` | `5.2 / 10.0°` | `3.3 / 9.2°` | `4.2 / 13.4°` |
| **`±30°`** | **`+25°`** | **`−57..+45°`** | **`3.9 / 11.5°`** | **`2.8 / 9.0°`** | **`4.2 / 13.4°`** |
| **`±35°`** | **`+25°`** | **`−57..+44°`** | **`3.9 / 10.6°`** | **`3.2 / 8.5°`** | **`4.2 / 13.4°`** |
| `±40°` | `+25°` | `−57..+44°` | `4.4 / 17.8°` | `3.6 / 13.4°` | `4.2 / 13.4°` |
| `±30°` | `+20°` | `−57..+45°` | `3.9 / 11.5°` | `2.8 / 9.0°` | `4.5 / 14.1°` |
| **`±30°`** | **`+30°`** | **`−57..+45°`** | **`3.9 / 11.5°`** | **`2.8 / 9.0°`** | **`3.2 / 11.8°`** |

- **Azimuth splay:** **`±30°` (to `±35°`)** is optimal. `±20°` narrows usable FOV; `±40°` opens a dip between `L/C/R` and degrades `−25..+25°` p90 to `17.8°`.
- **Elevation `U`-tilt:** **`+25°` to `+30°`** clearly outperforms `+20°` (canonical el p90 improves `11.4° → 9.3° → 7.6°` with no off-axis penalty at `15–35°` az). Do not go below `+25°`.
- **Elevation reference (`U − C`, `el_ref='c'`):** Eliminates the azimuth-coupled flat center of the old 3-ant `U − mean(L, R)` setup.

---

## 4. HMC7992 SP4T Switch Isolation & Shielding Budget

Evaluated in `sim/sweeps.py --only isolation` (`±30°` splay, `+25°` U-tilt, `18 dB` SNR, `K = 8 dB`):

| Switch Isolation | Cal Mode | EMA `−40..+40°` | El (`\|az\| ≤ 15°`) | Takeaway |
|---|---|---|---|---|
| `10 dB` | clean | `5.5 / 14.4°` | `10.2 / 17.3°` | Severe az & el corruption |
| `15 dB` | clean / leaked | `3.8 / 10.3°` / `4.0 / 11.0°` | `6.8 / 13.9°` / `12.2 / 17.3°` | Bare minimum for az; **cal cannot cancel leakage** (multipath shifts RF phase, hurting el) |
| **`20 dB`** | **clean** | **`2.3 / 6.5°`** | **`4.7 / 11.4°`** | Good azimuth, usable elevation |
| **`25–30 dB`** | **clean / leaked** | **`1.9–2.4 / 6.2–6.8°`** | **`2.7–4.0 / 8.8–10.5°`** | Hits theoretical clean-switch floor |

- **Bench verification target (Step C):** Aim for **`≥ 20–25 dB` unscrew drop** per port on the foil-shielded HMC7992 (`bench/switch_states.py`), not merely 15 dB.

---

## 5. Ten Real Production Bugs & Weaknesses Caught and Fixed by the Simulator

### Phase 1 & Phase 2 Bugs (4 Dec 2026)
1. **Single-Antenna Multipath Fade on `C` Spoofing `±45°` (`src/head_app.py:angle_from_4ant`):**
   - Matching only `(R−C, L−C)` let a `−5 dB` fade on `C` at `0°` shift both `d_rc` and `d_lc` by `+5 dB` (`45–55°` p90).
   - **Fix:** Symmetric common-mode-invariant weighted ML cost across all three pairs `(R−C, L−C, R−L)`. A `−5 dB` fade on `C` at `0°` stays `< 1°`.
2. **Sidelobe-Foldback Teleportation Beyond `C`'s First Null (`src/head_app.py:load_cal_4ant`):**
   - Calibration points past `C`'s first null (`~45–55°`) folded back onto `±20–25°` values.
   - **Fix:** Auto-trim 4-ant lookup curve at `argmax(R−C)` (`ang ≤ 0`) and `argmax(L−C)` (`ang ≥ 0`).
3. **Sidelobe (`±68°`) & Rear-Hemisphere (`±150°`) False-Zero Trap (`src/head_app.py:angle_from_4ant`, `scan_lock`):**
   - Matches real field observation (*drone behind perceived as in front*): a rear drone still produced `+6..+20 dB` on flat backlobes (`d_rc ≈ 0, d_lc ≈ 0`), trapping the pilot 70° off-target (`58/59` false locks).
   - **Fix:** 3-ant weighted RMS fit residual (`SIDELOBE_RES_DB = 3.2 dB`) with Schmitt acquisition (2 clean frames), IMU coasting over 1–2 bad frames, and `SIDE` drop after `SIDELOBE_STREAK = 3` → **`0/26` rear false locks**, centered in `2.99 s` (`0.1°` final).

### Phase 3A Bugs — Realistic RF/SDR/Multipath & Real `imu_pi.Attitude` (4–5 Dec 2026)
4. **CRITICAL — Close-Range Bearing Collapse & Sign-Flip from `snr_db` Self-Desense (`src/head_app.py:summarize_lock_burst`):**
   - At `SNR > 28 dB` (`< 150 m` on 400 mW FPV), AD9363 quadrature imbalance (`−28 dBc` I/Q image mirroring `−4 MHz → +4 MHz` inside `CMD_FPV_OFF`'s noise window) and FM chroma/Bessel tails lifted `noise_db` by `+7..+12 dB` *only* on the strongest antenna. Subtracting per-antenna `noise_db` crushed `d_rc`/`d_lc` (`−11.6/+2.9 dB → −0.4/−0.5 dB`) and flipped bearing sign (`−15° → +25°`).
   - **Fix:** Use shared `noise_ref = min(median(noise_db))` across all RX1 ports + thermal-noise-subtracted `lvl_by = noise_ref + 10·log10(max(10^(snr/10) − 1, 0.15))`. Close `IQ(−28 dBc)` OSD improved **`4.1/21.8°` (wide `13.4/22.2°`) → `2.8/5.8°` (wide `2.3/5.4°`)**; `+10 MHz` adj EMA improved **`5.0/15.9° → 2.3/6.6°`**; weak cliff (`4–8.5 dB`) false `SIDE` dropped **`13.0% → 0.0%`** (`brg 3.3/5.2° → 1.1/3.1°`).
5. **HIGH — Exact Reproduction & Fix of 26 Nov Field `AutoGain` Hunting (`src/head_app.py:AutoGain`):**
   - Single-burst raise logic caused `56 ↔ 46 dB` oscillation on fading FPV (`4` toggles in 8 s) and **`26 ↔ 56 dB` on pulsed Mavic O3 (`20` changes / `17` toggles in 8 s)**.
   - **Fix:** Keep immediate `−10 dB` drop at `peak ≥ 0.5`, widen raise hysteresis to `STEP + 6 dB` (`0.079`), and require sustained quiet captures (`RAISE_HOLD_S = 2.0 s` AND `RAISE_MIN_N = 3`, or a single `≥ 2.0 s` sweep) before stepping up → **0 toggles** on both FPV and Mavic O3 while preserving close-flyby recovery.
6. **HIGH — Overhead Drones (`+35..+55°` el) Falsely Dropped to `SIDE` (`src/head_app.py:is_overhead_4ant`, `scan_lock`):**
   - At `+35..+55°` elevation, `C` falls into its `−18 dB` vertical first null while splayed `R`/`L` sit on their `−14 dB` sidelobe (`res_db = 5–7 dB`), even though **`U − C = +8..+21 dB`** unambiguously proves the drone is above (vs `−2..+2 dB` when behind).
   - **Fix:** On-demand 9 ms `['el', 'c', 'el']` overhead probe when fit fails; if `U − C ≥ 2.5 dB` and `U − max(R, L) ≥ 1.8 dB`, display **`UP`** with top-row crosshair (`ROW − EL_ROWS`) instead of `SIDE`. Overhead `30–50°` false `SIDE` dropped **`44% → 0%`** (`>50°`: **`92% → 12%`**, `UP = 67%`); 360° rear false locks dropped **`2.4% → 1.2%`**.
7. **MEDIUM-HIGH — Pluto 40 MHz XO Spurs Starving `--max-src 8` & 3-Ant Wi-Fi False Mavic (`src/band_scan.py`):**
   - 26 Nov field logs (`1324`/`1335`) showed fixed Pluto internal spurs (`5760, 5866.7, 5920 MHz`, `25–128%` excess) consuming 4–8 of `--max-src 8` slots, while `max(contrast)` across 3 antennas pushed 20 MHz 5 GHz Wi-Fi to `5.2 > 5.0` (false Mavic).
   - **Fix:** Added pre-dwell narrowband CW spur filter `is_cw_spur()`, counted only lockable sources against `max_src`, and scaled 3-ant Mavic `cp_thr` by `1.3×` (`6.5`) → **`raw 8/8 (spurs=4) false=1` → `raw 4/8 (spurs=0) false=0`**.
8. **MEDIUM — `WorldTracker` Roll/Pitch Coupling & Pi Timing Stalls (`src/head_app.py`, `src/pluto_snr/client.py`):**
   - Under real 200 Hz `imu_pi.Attitude` + `15°` head roll (observed in 26 Nov logs) + `210 °/s` head flicks + `350 ms` Pi stalls, OSD p90 jumped to `11.0°`.
   - **Fix:** Upgraded `WorldTracker` to exact SO(3) `R_wb = R_z(-heading) @ R_y(-pitch) @ R_x(+roll)`, anchored stalled slots (`> 15 ms`) to `imu0` (`burst_imu_pose`), and added torn-burst coasting (`burst_imu_torn` for `> 8°` mid-burst turns) → OSD `4.2/11.0° → 3.8/9.8°` (5-seed mean `3.25/9.69° → 2.99/7.88°`).

### Phase 3B Bugs — Indoor Room Cal, Adaptive Near-Far LO, & Quantized OSD UX (5 Dec 2026)
9. **HIGH — `save_el_cal` / `df_live.monotonic` Elevation Truncation & Sign-Inversion (`src/df_live.py`, `src/head_app.py`):**
   - Sparse indoor elevation points with a single `0.47 dB` room standing-wave dip caused `df_live.monotonic()` to chop off `+3..+25°` (`1.5 m` room cal outdoor el error **`16.1°`**). Confirmed on the **real 26 Nov file `cal/head_el_20261126_0921.json`**, where `df_live.load_cal()` truncated `+17..+31°` and inverted the sign!
   - **Fix:** Added L2 isotonic non-decreasing projection (PAVA) `monotonic_increasing()` & `load_el_cal()` (auto-detected in `load_cal()` for elevation files; azimuth `monotonic()` unchanged). Real `cal/head_el_20261126_0921.json` now loads the full 6-point positive span `[−13.4°..+30.8°]` (`dEl = +6.15..+15.33 dB`), and `room_cal_to_outdoor_transfer` el error dropped **`16.1° → 3.6°`**.
10. **MEDIUM-HIGH — `+12 MHz` Near-Far Friendly Pilot vs Fixed `+4.0 MHz` Offset-LO (`src/pluto_snr/pluto_snr.c`, `client.py`, `src/head_app.py`):**
    - A 1 W friendly 15 m away at `+12 MHz` landed at `+8.0 MHz` when `LO = fc + 4.0 MHz`, saturating the 18 MHz LPF & noise window (`AutoGain` dropped to `16 dB`, lock fell to `9%`, `8.2/16.5°`).
    - **Fix:** Added mirrored `CMD_FPV_OFF_NEG = 8` (`LO = fc − 4.0 MHz`, rebuilt both `pluto_snr_host` and `pluto_snr_arm` `cortex-a9/NEONv1/GLIBC_2.17`) + `LoSideSelector` with anti-oscillation cooldown/hysteresis → `+12 MHz` near-far improved to **`2.2/5.6°` (`99%` lock, gain `46..56 dB`)**.
    - **Bonus UX Polish (`el_letter` & `SideUpHysteresis`):** Added `5.5°/3.5°` Schmitt trigger on `U`/`-`/`D` and 2-frame / `+1.5 dB` hysteresis on `SIDE ↔ UP`, cutting OSD mode flicker **`1.52 → 0.40 Hz` (−74%)** and vertical crosshair chatter **`1.17 → 0.55 Hz` (−53%)**.

---

## 6. Full-Stack Regression Results (`python3 -m sim.runner --suite all` — 19/19 PASS)

Runs the exact compiled C DSP (`src/pluto_snr/pluto_snr.c` via `sim/dsp_bridge.py`), `src/band_scan.py`, `src/imu_pi.py` (`Attitude`), `src/df_live.py`, `src/pluto_snr/client.py`, and `src/head_app.py` (including zero-duplication real `head_app.scan_lock()` in `scan_lock_full_ui`). **All 19/19 scenarios and 78/78 unit tests pass:**

| Suite | Scenario | Result | Key Metrics |
|---|---|---|---|
| **P2** | `band_scan_multi` | **PASS** | Blind scan found `fpv@5806.0` + real `mav@5785.8`, rejected 5 ms burst (`0` false FPV) |
| **P2** | `fast_flyby_stationary` | **PASS** | Real `E3`, 500 m / 35 m/s, 2D grid, 5° table cal, 25 dB iso: OSD **`2.3 / 5.3°`** (`−40..+40°`), el **`1.3 / 4.6°`** |
| **P2** | `closed_loop_head_track` | **PASS** | Active pilot + walking bob + BMI160 drift/skew: **WT-ON `1.5 / 3.1°`** (head `1.9°`) vs **WT-OFF `1.7 / 4.6°`** |
| **P2** | `close_flyby_autogain` | **PASS** | 500 → 25 → 500 m (+26 dB): `AutoGain` `56 → 26 → 36 dB`, OSD **`1.1 / 3.1°`** |
| **P2** | `tree_occlusion_reacq` | **PASS** | 2 s `−38 dB` trees: **`100%` `WEAK`**, **`71 ms`** re-acq, OSD **`1.9 / 3.7°`** |
| **P2** | `rear_hemisphere_acq` | **PASS** | Starts `+150°` behind: **`0/26`** false rear locks, centers in **`2.99 s`** (`0.1°` final) |
| **P2** | `mavic_o3_full_pipeline` | **PASS** | Real Mavic O3 IQ blind scan (`c=63.5`) → `CMD_MAVIC` lock: OSD **`3.5 / 13.1°`** (head `3.6°`) |
| **P2** | `adjacent_fpv_stress` | **PASS** | Equal-power `+20 MHz` adj FPV: OSD **`3.4 / 6.7°`** (`−40..+40°`) |
| **P3A** | `high_el_and_360_map` | **PASS** | 360° rear false **`1/84 (1.2%)`** \| front `SIDE` `5.6%` \| hi-el `UP=94%` \| ovh `30–50°`: **`0%` `SIDE`** (`34%` `UP`), `>50°`: `67%` `UP` |
| **P3A** | `max_range_weak_cliff` | **PASS** | 25 mW A8 at SNR `4–8.5 dB`: **`0.0%`** false `SIDE` (`res 1.27/2.84 dB`), brg **`1.1 / 3.1°`** |
| **P3A** | `agc_boundary_hunting` | **PASS** | Fading FPV: **`0` toggles** (`1` step); pulsed Mavic O3: **`0` toggles** (`3` steps) |
| **P3A** | `offset_lo_iq_image_and_spurs` | **PASS** | Pluto 40 MHz spurs + 2 Wi-Fi APs: `raw=4/8` (**`0` spurs, `0` false**) \| Close `IQ(−28 dBc)`: OSD **`2.8 / 5.8°`** (wide **`2.3 / 5.4°`**) |
| **P3A** | `head_flick_roll_and_real_imu` | **PASS** | Real 200 Hz `imu_pi.Attitude` + `15°` roll + `210 °/s` flicks + `350 ms` stalls: OSD **`3.8 / 9.8°`**, head **`1.5°`** |
| **P3A** | `ground_bounce_and_front_refl` | **PASS** | 2-ray Fresnel ground (el `2–7°`): `az 4.0/6.8°`, `el 5.5/10.0°` \| Front `−14 dB` wall mirror diagnostic: `36/37` spoof *(physical RF limit)* |
| **P3B** | `room_cal_to_outdoor_transfer` | **PASS** | 1.5 m room cal (`plx 3.0°`, `swing 0.95 dB`, wall bounce, tilt sag) → 500 m outdoor: `az 4.0/6.1°`, **`el 3.6°`** (10 m clean: `az 3.4/6.0°`, `el 4.6°`) |
| **P3B** | `quantized_osd_human_pilot` | **PASS** | OSD-only pilot (28-col / 3-row `U`/`-`/`D`, wrong-way initial search): centered `5.5 s`, end `0.6° az / 3.9° el`, flicker **`0.40 Hz`**, el chatter **`0.55 Hz`** |
| **P3B** | `near_far_lna_desense` | **PASS** | `1 W` friendly 15 m away (`E3_rotA` IQ): `+20 MHz` **`1.6/5.7°` (`93%` lock)** \| `+12 MHz` **`2.2/5.6°` (`99%` lock, gain `46..56 dB`)** |
| **P3B** | `udp_protocol_chaos` | **PASS** | Real `PlutoSnrClient` localhost UDP: **`0.00000 dB`** parity, `73` switches / **`0` mid-DMA violations**, recovers from drops/reordering/stale/disconnects |
| **P3B** | `scan_lock_full_ui` | **PASS** | Real `head_app.scan_lock()` end-to-end (`B1`/`B2` + 2 FPV + hopping Mavic + RC uplink): FPV1 `1.1°`, Mavic `5780 → WEAK → drop → reacq@5825` (`2.2°`) |

---

## 7. Sim-to-Real Validation Scorecard (`python3 -m sim.validate_real`)

Compares simulated statistical signatures directly against our real 26 Nov field logs (`logs/head_scan_20261126_{1314,1324,1335}.jsonl`), real Pluto IQ (`a8_ref`, `false_fpv_2026-11-25`), and real room grid (`cal/head_grid_20261126_0921.json`):

| Metric | Real 26 Nov Field | Simulator |
|---|---|---|
| 0.5 ms intra-capture block SNR spread (`p50 / p90 / p99`) | `2.30 / 4.80 / 12.60 dB` | `1.78 / 7.03 / 9.89 dB` |
| Consecutive `\|ΔdDB\|` stationary (`p50 / p90`) | `0.87 / 3.20 dB` | `0.89 / 2.42 dB` |
| Consecutive `\|ΔdDB\|` moving (`p50 / p90`) | `1.82 / 6.21 dB` | `3.39 / 5.60 dB` |
| Blind band-scan residual excess (`p50`) | `2.92%` | `2.48%` |
| Pluto XO spur humps/sweep (listed false FPVs) | `5.0` (`0.0` listed) | `3.5 → 0.5` (`0.0` listed) |
| Real Pluto NPZ `steady()` via C `CMD_SPEC` | A8 `1.00` vs room bursts `0.17` | exact match |

---

## 8. Verification Workflow (Run Before Hardware or Code Changes)

```bash
# Fast unit tests (~13 s; includes bit-for-bit C DSP bridge, canonical signs, UDP chaos & scan_lock injection)
python3 -m unittest discover -s tests -v

# Hardware & RF design sweeps (geometry, isolation, Offset-LO edge cases, real IQ, noisy cal)
python3 -m sim.sweeps [--only geometry|isolation|offset|realiq|cal]

# Full-stack 19-scenario pass/fail regression gate (suites: p2, p3a, p3b, all)
python3 -m sim.runner --suite all
python3 -m sim.runner --suite p3b
python3 -m sim.runner --only <scenario_name>

# Sim-to-Real scorecard against 26 Nov field logs & room calibration (~18 s)
python3 -m sim.validate_real
```
