# FPV Lock dDB Jitter & 4-Antenna SP4T Upgrade

## 1. FPV Lock dDB Jitter = PAL Picture Modulation (27 Nov 2026)

Offline analysis in `experiments/fade_2026-11-27/README.md` (inputs: 26 Nov field logs `head_scan_20261126_{1314,1324,1335}.jsonl` with `--lock-ms 6` + E3 desk `.cs8` + A8 room `.npz`):

- **Root cause:** Same-antenna FPV band level fluctuates ~1 dB within **3–6 ms** — just as much as 120–500 ms apart (helmet still). On the static E3 recording the power repeats cleanly at **20 ms (50/100 Hz = PAL field rate)**, and the full 0.3–8 MHz power moves identically to 0.3–5 MHz.
- **Common mode:** Field `az0 − az1` spectral difference is flat within ±0.2 dB across bins, so picture modulation affects both antennas identically and cancels if L and R are sampled simultaneously/interleaved.
- **Simulated dDB error from picture alone (E3, median / p90 / p99):**
  - Current (`L` 6 ms, `R` 6 ms ~79 ms later): `0.45 / 1.12 / 1.72 dB`.
  - 20 ms per antenna (one full PAL field): `0.08 / 0.51 / 1.59 dB`.
  - L/R alternating every 0.25–0.5 ms inside one 6 ms capture: **`0.03–0.06 / 0.10–0.17 dB`**.
  - *Caveat:* Field sub-ms variation is 3–5× larger than disarmed E3 (props/VTX?), favoring short interleaved slots.
- **Implications & decision order:**
  1. Zero-hardware check first: `--lock-ms 20` vs `6` with helmet still.
  2. Real jitter fix: interleave antennas (~0.25–0.5 ms slots) inside a single capture buffer. (Pi OS Trixie has `lgpio` and no `pigpio` DMA daemon; free GPIOs look like 27/22/23.)
  3. Pi speed-ups (thread overlap, `int16 → complex64` view, open-buffer sweep ~16 s → ~3–4 s) improve update rate only, not picture jitter.
  4. **Pluto-side C SNR daemon (`docs/plans/pluto_side_snr.md`) is parked:** its premise ("read L and R a few ms apart on the Pluto ARM at ~70 Hz") does **not** beat 3–6 ms PAL picture modulation. Revisit only if update rate itself becomes the bottleneck (and verify whether PlutoSky R2 brings out AD9363 GPO / Zynq GPIO pins first).

## 2. 4-Antenna Elevation Upgrade: SP4T Switch Selection (30 Nov 2026)

Goal: Add a 4th patch antenna so elevation uses a **matched up/down pair** (just like azimuth), eliminating the flat center seen with the 3-antenna `el − mean(az0, az1)` setup.

*4 Dec geometry (CAD, not printed):* **inverted T** — L / C / R at −30 / 0 / +30° plus U at +25° directly above C on its vertical centre line, so elevation can come from U − C with no azimuth coupling (`mount/helmet_t_mount.scad`, see `cad-and-printing.md`).

| Option | 5.8 GHz IL (typ/max) | RFC–RFx Isolation | Settle / Switch Time | Control & Supply | All-off State? | Notes |
|---|---|---|---|---|---|---|
| **HMC7992 SP4T** *(Recommended)* | 1.0 / 1.5 dB | 30 / 25 dB | **0.32 µs** (t_on 150 ns) | `A`/`B` (`VIH` ≥ 1.15 V), `VDD` 3.0–5.4 V | **No** (`LL`=RF1, `HL`=RF2, `LH`=RF3, `HH`=RF4) | Datasheet in `docs/HMC7992.pdf`. 50× faster than PE42540. **Requires DC-blocking caps on all RF pins** (eval BOM: 5× 100 pF 0402). |
| **PE42540 SP4T** *(Alternative)* | 1.0 / 1.3 dB | 33 / 28 dB | 14–15 µs (max 45 µs; max 25 kHz) | `V1`/`V2` (≥ 1.2 V), **`VDD` 3.0–3.55 V (abs max 4 V, never 5 V)** | **No** (`00`=RF1, `10`=RF2, `01`=RF3, `11`=RF4) | Absorptive; requires RF pins at 0 V DC (matches DC-grounded patches). |
| **3× HMC849A tree** *(Fallback)* | ~3.4 dB (2 stages) | ~52 dB | ~0.15 µs | 3.3 V | **Yes** (`EN` pin) | Higher loss, extra cables, but supports `EN` all-off gap marker for interleaved capture framing. |

### Mandatory Checks on HMC7992 (Updated 5 Dec 2026)

1. **DC-blocking caps check — PASSED (5 Dec 2026):** Verified by multimeter — all 5 inline DC-blocking capacitors (`RFC` + `RF1–RF4`) are populated on the board (safe for DC-grounded 0 Ω Maple patches).
2. **Shield box — PRINTED & ASSEMBLED (5 Dec 2026):** Two-layer foil-wrapped `hmc7992_box` is printed and assembled around the board.
3. **Live Pi + PlutoSky R2 + HMC7992 bench tests — PASSED (5 Dec 2026, `A=GPIO17`, `B=GPIO27`, antenna on `RF3`):**
   - **Truth table & isolation (`5800.5 MHz` CW):** `A=0, B=1` = `RF3`. With `RF1`/`RF2` 50 Ω terminated (`gain=60`, `RF3 SNR +31.2 dB`): `RF1 = -24.2 dB`, `RF2 = -26.1 dB` vs `RF3` (hits datasheet 25 dB min / meets 20–25 dB sim target); open adjacent `RF4 = -18.2 dB` (~6–8 dB open-SMA pickup).
   - **Pi Zero 2 W ↔ Pluto `pluto_snr` UDP (`maxcpus=2`, ping `0.64 ms`):** 4-ant FPV `38.1 ms` (`26.2 Hz`), 3-ant FPV `29.2 ms` (`34.2 Hz`), 4-ant Mavic O3 CP `124.5 ms` (`8.0 Hz`), 18-step `CMD_SPEC` sweep `1.68 s` (2-ant) / `2.33 s` (3-ant). Caught & fixed Trixie `scp -O` bug in `src/helmet_scan.sh` + installed `sshpass` on Pi.
   - **`CMD_DMA_DONE` 4-port switching bleed (live E3 FPV + Mavic O3):** Forward & reverse orders, cold-port `PIPE − SEQ` delta `-0.17..+0.14 dB` (zero bleed).
   - **Live Offset-LO FPV jitter (`E3 5665 MHz`, `RF3`):** Zero-IF `1 ms × 1` `|ΔL| = 0.991 / 1.725 dB` → Offset `+4 MHz` `1 ms × 3` **`0.123 / 0.276 dB`**, Offset `-4 MHz` `1 ms × 3` **`0.074 / 0.149 dB`** (8–13× live reduction).
   - **AD9363 5.8 GHz max manual gain:** `62 dB` (`65 dB` returns `-EINVAL / -22`).
   - **Minor open note (`band_scan.is_cw_spur`):** Real Pluto internal spurs (`5760`, `5919.2`, `5866`, `5820`, `5642.2 MHz`) stay harmlessly below OSD lock thresholds (`lvl 0.4–1.2 dB`, `band_snr 1.7–2.2 dB`), but waste ~1.4 s of dwell time because DC-hole interpolation widens `5760`/`5920` and positive-rectified side-bin noise raises `side_frac` above `0.08`.

## 3. 4–5 Dec 2026 Breakthrough: Pluto-Side `pluto_snr`, Adaptive Offset-LO `±4 MHz`, & Simulator Findings

Full numbers in `docs/findings/pluto_snr_4ant_and_sim.md` and `sim/README.md`:

- **Pluto-side C/NEON daemon (`src/pluto_snr/pluto_snr_arm`, live on `192.168.2.1:5800`, `maxcpus=2`):**
  - `CMD_DMA_DONE` pipelines Core 0 DMA + Pi HMC7992 GPIO flip + Core 1 NEON DSP: 4-ant FPV (`1 ms × 3` median) runs at **38.1 ms (26.3 Hz)**, 4-ant Mavic O3 CP (`12 ms`) at **122.3 ms (8.2 Hz)**, and full 18-step 5.8 GHz blind sweep (`CMD_SPEC`) drops from ~17 s to **1.67–2.32 s**.
- **FPV brightness jitter & adjacent-channel immunity solved:** ~85–90% of the 20 ms picture-rate fluctuation came from the `±0.3 MHz` DC notch eating the FM carrier at zero-IF. Tuning Pluto LO to **`fc ± 4.0 MHz` (`CMD_FPV_OFF = 7` / `CMD_FPV_OFF_NEG = 8`, adaptive `LoSideSelector`) + `1 ms × 3` interleaved median + shared `min(noise_db)` floor (`summarize_lock_burst`)** cuts `E3` `dDB` error from `0.288/0.452 dB` → **`0.010/0.031 dB`** and `A8` (with 5 ms bursts) from `0.315/0.803 dB` → **`0.036/0.210 dB`** with zero weak-signal loss, beats zero-IF across **all** offsets (`+10..+37 MHz` & `−2..+1 MHz` drift), and handles a `1 W` friendly 15 m away at `+12 MHz` (`2.2/5.6°`, `99%` lock).
- **Inverted-T geometry & isolation targets (`python3 -m sim.sweeps`):**
  - Splay **`±30°` (to `±35°`)** is optimal (`±40°` degrades p90 to `17.8°`); **`U` tilt `+25°` to `+30°`** clearly beats `+20°`.
  - HMC7992 shielding target: **`≥ 20–25 dB` unscrew drop** (15 dB still degrades elevation, and bench cal cannot cancel phase-varying multipath leakage).
- **10 real production bugs caught & fixed across Phases 1–3B (`78/78` `unittest`, `19/19` `sim.runner --suite all`, `sim.validate_real`):**
  1. Symmetric 3-pair ML `(R−C, L−C, R−L)` cost (`angle_from_4ant`) prevents single-ant `C` fades from spoofing `±45°`.
  2. `load_cal_4ant` auto-trims at `argmax(R−C)` / `argmax(L−C)` before sidelobe foldback.
  3. 3-ant fit residual (`SIDELOBE_RES_DB = 3.2 dB` + SNR-aware slack + Schmitt acquire/coast/drop) kills rear/sidelobe false locks (`58/59 → 0/26`, 360° rear false `1.2%`).
  4. Shared `min(noise_db)` + thermal-noise-subtracted `lvl_by` (`summarize_lock_burst`) fixes close-range AD9363 `−28 dBc` I/Q image self-desense (`4.1/21.8° → 2.8/5.8°`), `+10 MHz` adj bias (`5.0/15.9° → 2.3/6.6°`), and low-SNR `S+N` compression (`13% → 0%` false `SIDE`).
  5. `AutoGain` `STEP+6 dB` hysteresis + `2.0 s` / 3-burst quiet holdoff eliminates 26 Nov field hunting (FPV `4 → 0`, Mavic O3 `17 → 0` toggles).
  6. `is_overhead_4ant` + on-demand 9 ms `['el', 'c', 'el']` probe shows **`UP`** (top-row crosshair) instead of false `SIDE` when overhead (`+35..+55°` el) puts `C` in its vertical null (`44% → 0%` false `SIDE` at `30–50°` el).
  7. `band_scan.py`: pre-dwell `is_cw_spur()` filter + lockable-only `max_src` budget + `1.3×` 3-ant Mavic `cp_thr` eliminate Pluto 40 MHz XO spurs (`4 → 0`) and 5 GHz Wi-Fi false Mavic alerts (`1 → 0`).
  8. `WorldTracker` exact SO(3) `R_wb` + stalled-slot `imu0` anchoring (`burst_imu_pose`) + torn-burst coasting (`burst_imu_torn`) handle 200 Hz `imu_pi.Attitude` + `15°` roll + `210 °/s` flicks + `350 ms` Pi stalls (`4.2/11.0° → 3.8/9.8°`).
  9. Isotonic PAVA `df_live.monotonic_increasing` / `load_el_cal` fixes sparse room elevation dips truncating/inverting `cal/head_el_*.json` (verified on real `cal/head_el_20261126_0921.json`; 1.5 m room cal outdoor el error `16.1° → 3.6°`).
  10. `CMD_FPV_OFF_NEG = 8` + `LoSideSelector` + OSD `el_letter` (`5.5°/3.5°`) & `SideUpHysteresis` fix `+12 MHz` near-far desense (`9% → 99%` lock) and cut OSD flicker by 74% (`1.52 → 0.40 Hz`) and el chatter by 53% (`1.17 → 0.55 Hz`).

## 4. 5 Dec 2026 Update: Array Topology Verdict, Simulator Audit (19 Fixes) & `R,U,C,L` QFN / Rear-Gate Fixes

- **Inverted-T (`L, C, R, U`) vs. Classical 2×2 Quad (`LU, RU, LD, RD`) vs. Plus Cross (`L, R, D, U`):**
  - Classical Quad & Plus Cross suffer **100% / 99.7% passive rear-to-front spoofing** (`0.46–0.67 dB` residual) because all 4 squinted beams are equal at `(0°, 0°)` just like flat rear backlobes, plus Quad loses `−3.6..−9.1 dB` straight ahead and has `2.7×` worse Core 2D ML az RMSE (`5.28°` vs `1.96°`) from front/sidelobe ambiguity.
  - **Optimal Inverted-T CAD (`mount/helmet_t_mount.scad`):** Keep **`squint = 30°`**, **`el_tilt = 25°`** (or optional `28°–30°` for ~15–20% sharper sky el at the cost of weaker below-horizon `U`), and tight spacing **`side_gap = 1 mm`** (`~70–80 mm ≈ 1.4–1.5 λ` centers — closer is better for amplitude DF multipath cancellation & cal parallax, with zero front-face shadowing).
- **Adversarial Simulator Audit (19 bugs fixed in `sim/` + 12 new regression tests -> `90/90` unit tests):**
  - Fixed `[C-1]` `RealBmi160Sim.record()` `+61%` gyro over-integration at 3.1 ms cadence, `[H-1]` wideband Nyquist aliasing, `[H-2]` double AD9363 Butterworth LPF `H²`, `[H-3]` `_on_step()` `69°` stall timestamp mismatch, `[H-4]` vacuous `adjacent_fpv_stress`, plus `[M-1..M-9]` (continuous 3D zenith shadow, QFN port order, exact P1dB + active-slot gating, `exact_3d=True`, constant PSD, `float64` phase) and `[L-1..L-5]`.
- **3 real production & hardware fixes exposed by tightening the simulator (`16/19 → 19/19 PASS`, zero weakened thresholds):**
  1. **Optimal HMC7992 QFN mapping (`DEFAULT_SP4T_MAP = 'R,U,C,L'`):** Verified against `docs/HMC7992.pdf` Figs. 4, 8, 9, 11, 12, 23 — puts **`(U, C)` on opposite bottom corners `RF2–RF3 = 43.5/50 dB` (+13 dB over old `RF3–RF4 = 30.5 dB`)** and **`(R, L)` on opposite top corners `RF1–RF4 = 36/40.5 dB`** (`ground_bounce_and_front_refl` `8/10` seeds PASS, `el = 6.2°`). **Wire Step C in `RF1=R, RF2=U, RF3=C, RF4=L` order!**
  2. **RF-power-aware relative-to-peak leakage weighting (`14–20 dB → 0.05`) + C-deficit residual dual** in `src/head_app.py:angle_from_4ant()` (keeps shadowed front ports locked under 21 dB leakage while amplifying rear/high-el C-shadow residual).
  3. **Shared `FrontLockGate`** (`acquire_res_thr`, `ACQUIRE_MIN_SPREAD_DB = 4.0 dB`, `ACQUIRE_STREAK = 3` FPV / `2` Mavic, `ACQUIRE_MAX_JUMP_DEG = 15°`) + `WorldTracker.update_az()` 2-frame jump confirmation (`mavic_o3` p90 `18.1° → 9.0°`) + `AutoGain` isolated-crest tolerance -> **`0/84 (0.0%)`** rear false locks on 360° map, **`0/26`** on `5/5` rear seeds, **`100%`** high-el `UP` / **`0%`** false `SIDE`.

## 5. 6 Dec 2026 Live GPS-Grounded Field Test & Outdoor Calibration (`docs/field_tests/2026-12-06_field4_4ant_gps_results.md`)

- **Active wired helmet config (verified upright on table & outdoors):**
  - HMC7992 SP4T: `A=GPIO17`, `B=GPIO27`, **`--sp4t-map U,R,L,C`** (`RF1=U, RF2=R, RF3=L, RF4=C`).
  - BMI160 IMU: chip-side down with `+X` forward → **`--imu-mount +x-y-z`** (tracked 70° pan within `0.1°` and `+18.3°` pitch to `0.0°`).
  - Mobile Web HUD (`src/scan_web.py`, `--panel web:8080`) + startup auto-lock (`--lock-mhz <MHz>` added to `src/head_app.py`).
- **Field flights (`logs/field_2026-12-06/`, `BALUMBA` R1 `5658 MHz`):**
  - **Pi Zero 2 W reliability:** 100% continuous `20.8 Hz` (`cap_s = 39.1 ms`, `throttled=0x0`) across full 6 min (Pack 1) and 9.5 min (Pack 2, `11,800` frames) flights; zero drops.
  - **Betaflight SPI microSD quirk:** SpeedyBee F405 V3 SPI SD card stalled mid-flight (`18.5 s` at `1/4` in Pack 1; `147.4 s` / `1,081 m` at `1/8` in Pack 2, leaving `0xFF` padding). For future 10-min GPS tests, use `blackbox_sample_rate = 1/16` with `pids/motors/gyro/acc/setpoint` disabled, or EdgeTX radio telemetry SD logs.
  - **Baro drift catch:** `LOG00020.BFL` `baroAlt` (`baro_hardware=0`) drifted `+49.9 m` above true altitude (`104.5 m` vs `56.2 m`); `galt_m` matched Doppler `∫(-GPS_velned[2]) dt` to `0.63 m` RMS.
- **Link budget, 2-ray proof & `2.5 W` range:**
  - Empirical AD9363 gain steps (`52` in-flight transitions): `26→36 = +8.06 dB`, `36→46 = +4.36 dB`, `46→56 = +4.26 dB`, bench `56→62 = +3.57 dB` (NF `10.9 → 7.3 dB`).
  - Pack 2 `±6 dB` swings proved to be 2-ray road reflections (`U` at `+8.5 cm` above `C` nulled `0.59 s` outbound / `0.34 s` inbound before `C`, matching `h_C ≈ 0.63–0.70 m`); airframe shadowing negligible (`+0.06 dB`).
  - At `1,081 m` (in 2-ray trough, `gain=56`): `+12.81 dB` raw SNR (`+14.11 dB` corr). Empirical `2.5 W` Friis (`39.17 dB@100m` corr / `37.27 dB` raw): **`4.56 / 6.43 km`** (`6 / 3 dB`) at `gain=56` → **`5.73–6.87 km / 8.10–9.71 km`** at **`--gain 62`** (`3.22–4.86 km` even in 2-ray trough). Consistent `~9.5 dB` gap vs ideal Friis appears at both `25 mW` and `2.5 W`.
- **Outdoor 4-antenna calibration (`cal/head_curve_4ant_field_20261206.json`, `cal/head_el_4ant_field_20261206.json`):**
  - Real `5658 MHz` Maple patches have an asymmetric `−az` shallow shoulder (`d_lc ≈ −6.2 dB` vs model `−15.5 dB` at `−25°..−5°`), `~14%` wider `+az` lobe (`bw_pos=0.858`), and `C` port deficit (`L−C = +2.08 dB`, `U−C = +3.48 dB`).
  - Replaying `head_app.py` with the new outdoor curves cuts Pack 2 false `SIDE` **`16.3% → 0.1%`** (Pack 1 **`89.4% → 0.0%`**), Az WT MAE to **`2.14°`** (`2.09°` at `600–1,081 m`, `r = 0.967`), and El WT MAE **`9.53° → 3.63°`** (`med 2.14°`).
  - Latency: `~0 ms` head turns (200 Hz IMU), `28.5 ms` raw, `76.5 ms` `med3`, `154.5 ms` WT az (`+125.6 ms` measured ramp lag vs `126.0 ms` theory), `354.5 ms` WT el; zero degradation up to `15 °/s` (`1.46°` WT MAE).
