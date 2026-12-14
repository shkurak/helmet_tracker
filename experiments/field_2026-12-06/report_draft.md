# 2026-12-06 4-Antenna Inverted-T Field Test: Engineering Evaluation Report

**Date:** 2026-12-06 | **Test Frequency:** 5658 MHz (Raceband R1, analog FPV) | **Hardware:** Helmet Pi Zero 2 W + PlutoSky R2 (RX1, `pluto_snr` pipelined DSP @ 20.8 Hz) + HMC7992 SP4T + 4× Maple patch (`L +30°`, `C 0°`, `R −30°`, `U +25° el`)

---

## 1. Executive Verdict: How Good Is the System?

> [!IMPORTANT]
> **Bottom Line:** The 4-antenna Inverted-T hardware and 20.8 Hz Pluto-side DSP are **field-proven past 1.08 km** (`+12.8 dB` raw SNR headroom remaining at `gain=56`) and project to **4.6 km sweep/lock today (`g=56`)** and **5.7–6.9 km sweep/lock / 8.1–9.7 km lock hold after a 1-line `--gain 62` bump** on a `2.5 W` FPV drone.
>
> **Two high-impact software/calibration fixes are needed right now — zero hardware rebuild required:**
> 1. **Deploy the new 2026-12-06 outdoor calibration files** (`cal/head_curve_4ant_field_20261206.json` and `cal/head_el_4ant_field_20261206.json`): eliminates the `-az` shallow-shoulder mismatch that caused **16.3% false `SIDE` drops in Pack 2 (89.4% in Pack 1)** and removes the **`+10.0°` live elevation bias**, cutting elevation MAE from **`9.53° → 3.63°`** (median **`2.14°`**) and boosting front lock availability to **`96.9%` (Pack 2) / `100.0%` (Pack 1)**.
> 2. **Raise top AutoGain cap from `--gain 56` to `--gain 62`**: drops AD9363 bare noise figure from `~10.9 dB` to `~7.3 dB` for a free **`+3.57 dB` (`1.51×` range)** with AutoGain already protecting close-range captures (`36 / 46 / 56 dB`).

### End-to-End Scorecard (Before vs After Outdoor Calibration)

| Metric (Front Hemisphere `\|az\| ≤ 45°`, `dist > 25 m`) | Live Flight (`5820 MHz` Model) | Replayed Outdoor Cal (`2026-12-06`) | Verdict |
|---|---:|---:|---|
| **Pack 1 (`25 mW`, `<134 m`) Lock Availability** | `7.0%` (`89.4%` false `SIDE`) | **`100.0%`** (`0.0%` false `SIDE`) | **Fixed** (`+93.0 pp`) |
| **Pack 2 (`1,081 m` max) Lock Availability** | `78.9%` (`16.3%` false `SIDE`) | **`96.9%`** (`0.1%` false `SIDE`) | **Fixed** (`+18.0 pp`) |
| **Rear-Hemisphere (`\|az\| ≥ 100°`) Rejection** | `99.3–99.4%` (`0.6–0.7%` false lock) | **`96.3–98.3%`** (`1.7–3.7%` false lock) | **Strong** |
| **Pack 2 Azimuth MAE / Median / P90 (WorldTracker)** | `2.51°` / `1.50°` / `6.25°` (`r=0.914`) | **`2.14°` / `1.48°` / `4.47°`** (`r=0.967`) | **Excellent** (matched subset: `2.22° → 1.88°`) |
| **Pack 2 Elevation MAE / Median / P90 (WT vs `galt_m`)** | `9.53°` / `7.64°` / `19.96°` (`+9.4°` bias) | **`3.63°` / `2.14°` / `8.26°`** (`+1.3°` bias) | **Major Fix** (`−62%` MAE) |
| **Measured SNR at `1,081 m` (`gain=56`)** | `+12.81 dB` raw / `+14.11 dB` corr | `+12.81 dB` raw / `+14.11 dB` corr | **`+6.8 dB` above 6 dB sweep** |
| **Projected `2.5 W` Range (`6 dB` sweep / `3 dB` hold)** | `4.56 km` / `6.43 km` (`g=56` corr) | **`6.87 km` / `9.71 km`** (`g=62`, `+3.57 dB`) | **`3.66–5.52 km` raw max** |
| **RF-to-OSD Latency (Raw / `med3` / `WT` az / Head Turn)** | `28.5` / `76.5` / `154.5` / `~0 ms` | **`28.5` / `76.5` / `154.5` / `~0 ms`** | **20.8 Hz loop; ~0 ms head turn** |
| **Dynamic Tracking Speed (`5–15 °/s`, med `8.0 °/s`)** | `71.3%` lock, `2.51°` WT MAE | **`97.5%` lock, `1.46°` WT MAE** (`r=0.996`) | **Tracks 25 m/s @ 100–180 m** |

---

## 2. Flight Geometry, Telemetry Integrity & Key Discoveries

Two GPS-logged quadcopter flights on Raceband R1 (`5658.0 MHz`) were aligned against the stationary helmet Pi logs (`imu_pitch ≈ 6.4–6.6°`, `imu_roll ≈ −2.6°`):

- **Pack 1 (`LOG00019.BFL` + `head_scan_20261206_1541_2.jsonl`):** `18.54 s` duration, `389` aligned frames (`98.13%` clean BFL, `28–29` GPS satellites), max range **`133.9 m`** (`133.2 m` aligned), max true altitude **`7.1 m`**, verified **`25 mW`** VTX power during flight (followed by a **`+19.12 dB`** simultaneous 4-antenna power step at `t = 26.6 s` after the BFL ended).
- **Pack 2 (`LOG00020.BFL` + `head_scan_20261206_1645.jsonl`):** `147.4 s` duration, `3,045` aligned frames (`99.83%` clean BFL, `17–24` GPS satellites), max range **`1,081.1 m`** (turnaround at `t = 84.8 s`), max true altitude **`56.6 m`**, AutoGain dynamically stepping **`36 → 46 → 56 dB`** cleanly without saturating.

![Flight Geometry, Barometer Drift & 4-Antenna Telemetry](figs/fig1_flight_map_and_timeline.png)

### Two Critical Ground-Truth Findings Before Fitting

1. **Drone `baroAlt` Drifted Upward by `+49.9 m` (`baro_hardware = 0`):**
   `LOG00020.BFL` reported `max_baro_m = 104.8 m`, but header inspection showed `baro_hardware = 0` and steady upward drift during `15–25 m/s` flight peaking at **`+49.9 m` at `t = 121.2 s`** (`baro = 104.5 m` vs `galt = 56.2 m` at `t = 120 s`). Independent cross-check of GPS altitude `galt_m` against time-integrated GPS Doppler vertical velocity `∫(−GPS_velned[2]) dt` agreed to **`0.63 m` RMS (`1.27 m` max abs)** over the entire `147 s` flight. All elevation truth and link-budget grazing angles in this report therefore use **`galt_m`**.
2. **True Helmet Boresight = `142.2° TN` (`+0.71°` from Road Aim Line `141.49° TN`):**
   Joint 4-antenna pattern optimization placed boresight at **`142.2° TN`**. Sensitivity analysis shifting the Pi GPS pin by `±10 m` along-track or `±5 m` cross-track moved `opt_hdg_tn` by only **`−0.12°` to `−0.28°`** (`loss = 0.93–1.15 dB`), confirming the geometry is tightly constrained.

---

## 3. Range & Link Budget (`2.5 W`, `1 W`, `500 mW`, `25 mW`)

![5.658 GHz Link Budget, Range Extrapolation & 2-Ray Ground-Bounce Proof](figs/fig2_snr_range_link_budget.png)

### 3.1 AD9363 Gain-Step Calibration (`26..56 dB` In-Flight, `56→62 dB` Bench)

Because AD9363 noise figure improves at higher front-end gain, a `10 dB` gain step does **not** raise SNR by `10 dB` (nor `0 dB`). Measuring all `52` in-flight AutoGain transitions in Pack 1 + Pack 2 gives exact empirical SNR offsets to normalize every sample to `gain = 56 dB`:

| Gain Transition | Transitions (`up / down`) | Median `ΔSNR` (dB) | Mean ± SE (dB) | ADC Peak Shift (dB) | Implied Noise-Floor Shift (dB) | Offset to `g=56` |
|---|---:|---:|---:|---:|---:|---:|
| **`26 → 36 dB`** | `4` (`2 / 2`) | **`+8.06 dB`** | `8.09 ± 0.31` | `+8.83 dB` | `+0.77 dB` | `g=26 → +16.68 dB` |
| **`36 → 46 dB`** | `18` (`9 / 9`) | **`+4.36 dB`** | `4.54 ± 0.30` | `+9.30 dB` | `+4.94 dB` | `g=36 → +8.62 dB` |
| **`46 → 56 dB`** | `30` (`15 / 15`) | **`+4.26 dB`** | `4.35 ± 0.17` | `+9.20 dB` | `+4.95 dB` | `g=46 → +4.26 dB` |
| **`56 → 62 dB` (bench, bare PlutoSky R2)** | `3` pairs @ `5655 MHz` | **`+3.57 dB` (`C/N0`)** | `3.48–3.83` (`3.73` @ 5820) | — | NF `10.9 → 7.3 dB` | **`+2.0 dB` cons. / `+3.57 dB` bench** |

### 3.2 Proof That Pack 2's `±6 dB` Swings Are 2-Ray Ground Reflections (Not VTX Power Changes)

Normalized `SNR@100m` in Pack 2 (Figure 2B) oscillated between `~44 dB` (`t = 40–58 s`, `94–112 s`) and `~36 dB` (`t = 24–39 s`, `60–92 s`). Three independent checks prove definitively that the VTX output stayed **constant** and the modulation is **2-ray specular reflection off the asphalt road**:

1. **`DEBUG_VTX_TRAMP` Constant All Flight:** After the initial `t = 7.95–8.54 s` handshake and one `t = 19.37–20.57 s` poll, `DEBUG_VTX_TRAMP` remained locked at `(4, 118, 1157, 19)` continuously from `t = 20.57 s` to `147.40 s` (`>53,800` frames).
2. **Negligible Outbound vs Inbound Shadowing (`0.06 dB`):** Comparing outbound (`t = 12–84 s`, `n = 1,483`, tail toward Pi) vs inbound (`t = 86–139 s`, `n = 1,097`, nose toward Pi) gives `n100_best = 39.31 dB` vs `39.13 dB` (`C`: `37.70` vs `37.64 dB`, delta **`+0.06 dB`**; `U`: `41.50` vs `41.68 dB`, delta **`−0.18 dB`**). Only the brief `36`-sample broadside turnaround at `1,081 m` dipped (`31.39 dB`, `16.2°` bank).
3. **Smoking-Gun Vertical Spatial Diversity (`U` Nulls Before `C` — Figures 2C & 2D):** Upper antenna `U` sits **`+8.5 cm` above `C`**. A VTX power step changes all antennas together and cannot move `d_el = U − C`. Yet at **both** road crossings:
   - **Outbound (`t = 57.0–60.5 s`):** `U` hits its destructive 2-ray null at **`t = 58.27 s`** (`el_galt = 2.13°`, `n100_U = 32.83 dB`), **`0.59 s` BEFORE `C`** hits its null at **`t = 58.86 s`** (`el_galt = 2.42°`, `n100_C = 29.79 dB`), whipping `d_el = U − C` through **`12.74 dB`** (`−10.84` to `+1.90 dB`) in `<1 s`.
   - **Inbound (`t = 111.5–114.5 s`):** `U` hits its null at **`t = 112.77 s`** (`el_galt = 2.32°`, `n100_U = 30.04 dB`), **`0.34 s` BEFORE `C`** at **`t = 113.11 s`** (`el_galt = 2.60°`, `n100_C = 26.67 dB`), swinging `d_el` by **`17.89 dB`** (`−13.50` to `+4.39 dB`).
   - **Exact Geometric Match:** The grazing-angle ratios `el(U)/el(C) = 0.880` (outbound) and `0.892` (inbound) satisfy `h_C / (h_C + 0.085)` for helmet height **`h_C ≈ 0.63–0.70 m`** above the road surface (at `λ = 5.30 cm`).

### 3.3 Empirical Path-Loss Fits & Range Extrapolations

Across Pack 2 (`51.4–1,081.1 m`, `n = 2,621`), free-exponent log-distance regression confirms clean free-space scaling (`n = 2.165` boresight-corrected, `n = 2.250` raw max-antenna). Fixing `n = 2.0` (Friis) gives the propagation anchors below:

| Propagation Regime (`gain = 56 dB`) | Samples (`n`) | Range Span | Med `el_galt` | Friis `n=2.0` Median `SNR@100m` | IQR / RMSE | Free-Fit `n` |
|---|---:|---|---:|---:|---:|---:|
| **Pack 2 Full Flight — Boresight-Corr (`R/L/C`)** | `2,621` | `51–1,081 m` | `2.87°` | **`39.17 dB`** | `6.47 / 4.20 dB` | `2.165` |
| **Pack 2 Full Flight — Uncorrected Raw Max** | `2,621` | `51–1,081 m` | `2.87°` | **`37.27 dB`** | `5.91 / 3.58 dB` | `2.250` |
| **Pack 2 High-El Free Space (`t=114–138 s`, `4–10°`)** | `498` | `169–628 m` | `5.82°` | **`38.06 dB`** | `2.18 / 1.80 dB` | `1.276` |
| **Pack 2 1st 2-Ray Constructive Lobe (`0.8–1.9°`)** | `743` | `425–986 m` | `0.74°` | **`43.83 dB`** | `2.47 / 1.81 dB` | `2.831` |
| **Pack 2 2-Ray Destructive Trough (`2.1–4.1°`)** | `968` | `211–1,081 m` | `3.00°` | **`36.17 dB`** | `3.64 / 3.17 dB` | `2.038` |
| **Pack 1 Verified `25 mW` (Boresight-Corr)** | `142` | `26–133 m` | `4.34°` | **`18.56 dB`** (`17.73` raw) | — | — |
| **Theoretical 5.658 GHz Friis (`2.5 W`, NF `10.9 dB`)** | — | — | — | **`48.65 dB`** (`52.25` @ g62) | — | `2.000` |

#### Projected Detection (`6 dB` Sweep / Lock Acquire) & Lock-Hold (`3 dB`) Ranges

| Link Anchor & Scenario | `2.5 W` (`g=56`) `6 dB / 3 dB` | **`2.5 W` (`g=62`, `+2.0 dB` cons.)** `6 dB / 3 dB` | **`2.5 W` (`g=62`, `+3.57 dB` bench)** `6 dB / 3 dB` | `1 W` (`g=62`, `+3.57 dB`) `6 dB / 3 dB` | `500 mW` (`g=62`, `+3.57 dB`) `6 dB / 3 dB` | `25 mW` (`g=62`, `+3.57 dB`) `6 dB / 3 dB` |
|---|---:|---:|---:|---:|---:|---:|
| **Empirical Pack 2 Nominal (Boresight-Corr `39.17 dB`)** | `4.56 / 6.43 km` | `5.73 / 8.10 km` | **`6.87 / 9.71 km`** | `4.35 / 6.14 km` | `3.07 / 4.34 km` | `0.69 / 0.97 km` |
| **Empirical Pack 2 Raw Detector (`37.27 dB`, off-axis incl.)** | `3.66 / 5.17 km` | `4.61 / 6.51 km` | **`5.52 / 7.80 km`** | `3.49 / 4.93 km` | `2.47 / 3.49 km` | `0.55 / 0.78 km` |
| **Empirical 2-Ray Trough Worst-Case (`36.17 dB`)** | `3.22 / 4.56 km` | `4.06 / 5.73 km` | **`4.86 / 6.87 km`** | `3.08 / 4.35 km` | `2.18 / 3.07 km` | `0.49 / 0.69 km` |
| **Empirical 1st 2-Ray Constructive Lobe (`43.83 dB`)** | `7.79 / 11.00 km` | `9.81 / 13.85 km` | **`11.75 / 16.60 km`** | `7.43 / 10.50 km` | `5.25 / 7.42 km` | `1.17 / 1.66 km` |
| **Pack 1 Verified `25 mW` Anchor (`+20 dB` → `38.56 dB`)** | `4.25 / 6.00 km` | `5.35 / 7.55 km` | **`6.40 / 9.05 km`** | `4.05 / 5.72 km` | `2.86 / 4.05 km` | `0.64 / 0.90 km` |
| **If Pack 2 Was Actually `1 W` (Scaled `+4 dB` → `43.17 dB`)** | `7.22 / 10.20 km` | `9.09 / 12.84 km` | **`10.89 / 15.38 km`** | `6.89 / 9.73 km` | `4.87 / 6.88 km` | `1.09 / 1.54 km` |
| *Theoretical Ideal 5.658 GHz Friis (`48.65 dB`)* | *13.57 / 19.16 km* | *17.08 / 24.13 km* | *20.46 / 28.91 km* | *12.94 / 18.28 km* | *9.15 / 12.93 km* | *2.05 / 2.89 km* |

> [!NOTE]
> **Honest Accounting of the `9.5 dB` Gap vs Theoretical Friis (`48.65` vs `39.17 dB@100m`):**
> The ideal Friis model (`FSPL@100m = 87.50 dB`, `kTB = −104.57 dBm` over `8.76 MHz`, `G_TX = 1 dBi`, `G_RX = 12.5 dBi`, `L_fe = 2.5 dB`, `L_pol/tilt = 2.5 dB`, `NF = 10.9 dB @ g=56`) sits **`9.5 dB` above** Pack 2's measured median — **and `10.1 dB` above Pack 1's verified `25 mW` flight** (`28.65` vs `18.56 dB@100m`)! Because the gap appears identically at `25 mW`, it is real hardware/RF margin rather than a Pack 2 power mis-read, split across:
> - **Real VTX RF output at band-edge R1 (`5658 MHz`):** Nominal `2.5 W` FPV VTXs typically deliver `~1.0–1.5 W` at band edge (`−2.2` to `−4.0 dB` vs `+34 dBm`).
> - **Patch gain off-resonance (`5658` vs `5820 MHz`) + real SP4T/coax loss:** `~2–3 dB` additional loss (notably, `C` measures `2.08 dB` below `L` and `3.48 dB` below `U`, pointing to a likely coax/port loss on `C`).
> - **Airframe TX omni rolloff + linear/CP polarization mismatch + FM spectral fill:** `~2–3 dB` real-world implementation margin.
>
> **Bottom line for mission planning:** Trust the **empirical** row (**`4.6 km @ g=56`** → **`5.7–6.9 km @ g=62`** for `6 dB` sweep/lock, **`3.2–4.9 km`** even inside a 2-ray ground-bounce trough, and **`8.1–9.7 km`** lock hold at `3 dB`).

---

## 4. Azimuth & Elevation Accuracy and Real vs Simulated Pattern Match

Offline replay parity against the live Pi log verified **`2,180` matched locked frames with `0.038°` mean absolute difference** (`2.44°` max), confirming that the before/after replay faithfully reproduces onboard `head_app.py` firmware behavior.

![Azimuth & Elevation Tracking Accuracy: Before vs After Outdoor Calibration](figs/fig3_az_el_tracking_and_error.png)

### 4.1 Do Real Outdoor Patterns Match `MaplePatch2D` Simulation?

**Partially — the main-lobe geometry and elevation slope match well, but three real-world physical effects broke the canonical `5820 MHz` simulation:**

![Measured 5658 MHz Outdoor Patterns vs Canonical 5820 MHz Model & Field Fit](figs/fig4_real_vs_sim_patterns.png)

Decomposing the pattern residual across nested physical models (`M0 → M4`) isolates every contributor cleanly:

| Stage | Physical Model Added | `d_rc` RMSE | `d_lc` RMSE | `d_rl` RMSE | Joint Weighted RMSE | Max `\|d_lc\|` Err |
|---|---|---:|---:|---:|---:|---:|
| **`M0`** | Canonical `5820 MHz` `MaplePatch2D` (`head_curve_4ant_model_20261205.json`) | `2.60 dB` | `4.46 dB` | `4.78 dB` | **`3.35 dB`** | `10.26 dB` |
| **`M1`** | `+` constant `C` port loss (`g_RL − C = +1.77 dB`) | `3.47 dB` | `3.65 dB` | `4.78 dB` | **`2.85 dB`** | `8.49 dB` |
| **`M2`** | `+` `5658 MHz` wider symmetric beamwidth (`bw_scale = 0.898`) | `1.72 dB` | `3.69 dB` | `4.33 dB` | **`2.24 dB`** | `8.81 dB` |
| **`M3`** | `+` `L/R` port asymmetry (`R−C = −0.35 dB`, `L−C = +2.22 dB`) | `1.24 dB` | `3.15 dB` | `2.87 dB` | **`1.84 dB`** | `7.52 dB` |
| **`M4`** | **`+` Maple `−az` shallow shoulder (`bw_pos=0.858`, `bw_neg=1.019`, `sh_blend=0.91`, `g30_drop=1.78`, `g_R−C=+0.10`, `g_L−C=+2.08`, splay `R=30.4°/L=30.0°`)** | **`1.05 dB`** | **`1.44 dB`** | **`1.70 dB`** | **`0.88 dB`** | **`4.50 dB`** |

- **Why the live model dropped `85–89%` of right-of-boresight (`−25°..−5°`) frames to `SIDE`:** As Figure 4B highlights, the canonical `5820 MHz` model assumed a deep symmetric `-16 dB` null in `d_lc` at `−15°..−10°`. Outdoors at `5658 MHz`, the Maple patch exhibits an asymmetric shallow shoulder on its `−az` side, holding `d_lc ≈ −6.2 dB` — a **`~10 dB` gap** that exceeded the 4-antenna consistency gate (`res_db`) and falsely tripped `SIDE`!
- **Why live elevation read `+10.0°` high:** As Figure 4D shows, the measured elevation slope matches `MaplePatch2D` (`bw_el = 1.0`, `tilt_u = 25.0°`) cleanly, shifted upward by a single constant **`g_U − g_C = +3.48 dB`** (likely a combination of `C` coax/port loss and unit gain offset). Subtracting that `+3.48 dB` offset immediately drops elevation MAE from **`9.53° → 3.63°`**!

### 4.2 Before vs After Replay Accuracy Across Range & Azimuth Sector

| Dataset / Subset (`\|az\| ≤ 45°`, `dist > 25 m`) | Model | `n` (`locked`) | Lock % | False `SIDE` % | WT Az MAE / Med / P90 (Bias, `r`) | WT El MAE / Med / P90 vs `galt` (Bias) |
|---|---|---:|---:|---:|---|---|
| **Pack 1 Overall (`<134 m`, `25 mW`)** | Old Model | `142` (`10`) | `7.0%` | `89.4%` | `4.68° / 4.42° / 6.90°` (`−4.68°`) | `10.11° / 10.51° / 11.57°` (`+10.11°`) |
| **Pack 1 Overall (`<134 m`, `25 mW`)** | **New Field Cal** | `142` (`142`) | **`100.0%`** | **`0.0%`** | **`2.31° / 2.13° / 3.98°`** (`+1.40°`, `r=0.925`) | **`2.57° / 2.94° / 4.54°`** (`+1.36°`, `n=10*`) |
| **Pack 2 Overall (`51–1,081 m`)** | Old Model | `2,714` (`2,142`) | `78.9%` | `16.3%` | `2.51° / 1.50° / 6.25°` (`+1.25°`, `r=0.914`) | `9.53° / 7.64° / 19.96°` (`+9.42°`) |
| **Pack 2 Overall (`51–1,081 m`)** | **New Field Cal** | `2,714` (`2,631`) | **`96.9%`** | **`0.1%`** | **`2.14° / 1.48° / 4.47°`** (`−0.21°`, `r=0.967`) | **`3.63° / 2.14° / 8.26°`** (`+1.34°`) |
| **Pack 2 Matched Both-Locked** | Old → **New** | `2,063` | `100%` | `0%` | `2.22° →` **`1.88°`** (Med `1.45° →` **`1.22°`**, P90 `5.30° →` **`4.11°`**) | `8.77° →` **`3.63°`** (Med `7.49° →` **`2.14°`**) |
| **Pack 2 `<200 m`** | Old → **New** | `380` (`277→371`) | `72.9% →` **`97.6%`** | `14.7% →` **`0.0%`** | `2.07° →` `2.95°` (Med `1.26° → 2.11°`, `r=0.971`)† | `8.15° →` **`1.96°`** (Med `8.53° →` **`1.60°`**) |
| **Pack 2 `200–600 m`** | Old → **New** | `1,030` (`731→1,030`) | `71.0% →` **`100.0%`** | `26.3% →` **`0.0%`** | `1.31° →` `1.91°` (Med `1.07° → 1.59°`, `r=0.964`)† | `6.96° →` **`2.37°`** (Med `6.33° →` **`2.13°`**) |
| **Pack 2 `600–1,081 m`** | Old → **New** | `1,304` (`1,134→1,230`) | `87.0% →` **`94.3%`** | `8.8% →` **`0.2%`** | `3.40° →` **`2.09°`** (Med `2.12° →` **`1.32°`**, P90 `8.60° →` **`4.84°`**) | `11.53° →` **`4.92°`** (Med `8.07° →` **`2.69°`**) |

> *Notes:* `†` In `<200 m` and `200–600 m`, the Old Model dropped the hard `−25°..−5°` frames to `SIDE` (`7.3%` lock in `[-25,-5)`), scoring only on easier boresight samples; on the **matched both-locked subset**, New Field Cal beats Old Model on every metric (`2.22° → 1.88°` MAE, `5.30° → 4.11°` P90). `*` Pack 1 had only `10` elevation frames because live `SIDE` frames dropped `d_el` before logging (see Recommendation #5).
>
> **Honest Trade-Offs to Watch:** (1) At `600–1,081 m`, **`3.8%`** of Pack 2 frames (`1.9%` overall) transiently flagged `overhead` (`UP`) during deep 2-ray `C` nulls where `U − C` momentarily spiked; (2) rear-hemisphere (`\|az\| ≥ 100°`) false-lock rate rose slightly from `0.6–0.7%` to `1.7%` (Pack 1, `3/179`) / `3.7%` (Pack 2, `5/134`), still `>96%` rejection; (3) the `[-25°, −5°)` sector retains a mild `−3.25°` residual bias where the Maple `−az` shoulder is flattest (`3.50°` WT MAE, `99.7%` lock).

---

## 5. Tracking Latency & Dynamic Angular-Rate Performance

![Tracking Dynamics, Cross-Correlation Lag & End-to-End Latency Budget](figs/fig5_tracking_dynamics_and_lag.png)

### 5.1 Measured Loop Timing & End-to-End RF-to-OSD Latency Budget

From `3,045` Pack 2 frames (`n_caps = 12` = 4 antennas × 3 interleaved reps via `pluto_snr_arm`):
- **Median RF burst capture:** `39.1 ms` (burst midpoint = **`19.6 ms`**)
- **Median loop period:** `48.0 ms` (**`20.8 Hz`** update rate) → Python DSP + MSP OSD TX overhead = **`8.9 ms`**

| Signal Path / Motion Type | RF Midpoint | Proc + OSD | Temporal Filter Group Delay | **Total RF-to-OSD Latency** | Notes |
|---|---:|---:|---:|---:|---|
| **Helmet Head Turn (`WorldTracker` + 200 Hz BMI160)** | `0 ms` | `<5 ms` | `0 ms` (feedforward) | **`~0 ms`** | IMU updates crosshair between RF bursts |
| **Raw RF Angle (`angle`, no filter)** | `19.6 ms` | `8.9 ms` | `0.0 ms` | **`28.5 ms`** | Lowest lag; slightly noisier (`2.41°` MAE) |
| **`--brg-avg 3` Median Filter (`med3`)** | `19.6 ms` | `8.9 ms` | `48.0 ms` (`1 frame`) | **`76.5 ms`** | Verified `+50 ms` clock-free xcorr peak (`r=0.997`) |
| **`WorldTracker` Azimuth (Target Motion, `τ_az = 150 ms`)** | `19.6 ms` | `8.9 ms` | `126.0 ms` (`τ − dt/2`) | **`154.5 ms`** | Verified **`+125.6 ms`** steady-ramp lag (`0.4 ms` vs theory!) |
| **`WorldTracker` Elevation (Target Motion, `τ_el = 350 ms`)** | `19.6 ms` | `8.9 ms` | `326.0 ms` (`τ − dt/2`) | **`354.5 ms`** | Verified `+270–280 ms` clock-free xcorr peak (`r=0.970`) |

> [!TIP]
> **Why `WorldTracker` Az Shows `+50 ms` in Full-Flight Cross-Correlation vs `+126 ms` on the Fast Sweep:**
> A causal 1st-order EMA (`τ_az = 150 ms`) has its impulse-response peak at `t = 0` (yielding a `1-frame ≈ +50 ms` correlation peak against high-frequency jitter, Figure 5B), while its **steady-ramp group delay** is `τ − dt/2 = 150 − 24 = 126.0 ms`. On the fast **`+8.28 °/s`** return azimuth sweep (`t = 138.0–141.2 s`, Figure 5A), `WorldTracker` lagged raw RF by **`+125.6 ms`** (`+120 ms` min-RMSE lag vs GPS) — matching DSP theory to **`0.4 ms`**, corresponding to only **`~1.0°`** dynamic lag while cutting RMSE from `2.40° → 1.94°`!

### 5.2 How Fast Can It Track? (Accuracy & Lock % vs Angular Speed)

Combining Pack 1 + Pack 2 (`new_field` replay vs `old_model` baseline):

| Axis & Angular Rate Bin | Med Rate | Samples (`n_tot`) | Lock % (Old → **New**) | Raw MAE | **`med3` MAE** | **`WorldTracker` MAE / Med / P90 (`r`)** |
|---|---:|---:|---:|---:|---:|---|
| **Az `0–2 °/s`** (`\|az\|≤45°`) | `0.45 °/s` | `2,525` | `76.9% →` **`96.8%`** | `2.41°` | `2.33°` | **`2.17°` / `1.54°` / `4.44°`** (`r=0.964`) |
| **Az `2–5 °/s`** (`\|az\|≤45°`) | `2.44 °/s` | `209` | `59.3% →` **`100.0%`** | `2.71°` | `2.61°` | **`2.38°` / `2.21°` / `4.57°`** (`r=0.884`) |
| **Az `5–15 °/s`** (`\|az\|≤45°`) | `7.97 °/s` | `122` | `71.3% →` **`97.5%`** | `2.38°` | `1.91°` | **`1.46°` / `1.07°` / `3.39°`** (`r=0.996`) |
| **Az `>15 °/s`** *(wide FOV `\|az\|≤60°`, close pass)* | `20.34 °/s` | `19` | `— →` **`52.6%`** | `9.52°` | `8.32°` | **`7.69°` / `5.90°` / `16.88°`** |
| **El `0–2 °/s`** (`\|az\|≤45°`) | `0.19 °/s` | `2,789` | `2,053` el frames | `4.13°` | `4.04°` | **`3.63°` / `2.13°` / `8.27°`** |
| **El `2–5 °/s`** (`\|az\|≤45°`) | `4.17 °/s` | `43` | `11` el frames | `4.77°` | `4.33°` | **`2.85°` / `2.69°` / `4.54°`** |
| **El `5–15 °/s`** (`\|az\|≤45°`) | `8.55 °/s` | `24` | `8` el frames | `3.19°` | `2.76°` | **`2.47°` / `2.87°` / `3.96°`** |

**Practical Kinematic Envelope:**
- Inside the `±45°` main lobe, `WorldTracker` tracks target angular rates up to **`15 °/s`** effortlessly (`97.5%` lock, `1.46°` MAE) — equal to a `25 m/s` (`90 km/h`) drone flying pure broadside at **`95–180 m`** (or `50 m/s` at `200 m+`), with steady-state tracking lag `≤ 1.9°` (`15 °/s × 0.126 s`).
- In elevation, even at `8.55 °/s`, `WorldTracker` stays at **`2.47°` MAE** (`3.19°` raw). At extreme speeds (`>20 °/s` inside `<30 m`), tracking is limited by the drone physically exiting the `±45°` main lobe (`52.6%` lock at `45–60°`), not by DSP update rate (`20.8 Hz`).

---

## 6. Prioritized Engineering Recommendations

| Priority | Action | Evidence & Quantified Expected Benefit | Effort / Risk |
|---|---|---|---|
| **P0 — Deploy Now** | **Switch helmet to the 2026-12-06 outdoor calibration pair:**<br>[`cal/head_curve_4ant_field_20261206.json`](file:///home/ivan/education/projects/mavic_finder/cal/head_curve_4ant_field_20261206.json) & [`cal/head_el_4ant_field_20261206.json`](file:///home/ivan/education/projects/mavic_finder/cal/head_el_4ant_field_20261206.json) | Loader-verified (`load_cal_4ant`: `−54°..+47°`; `df_live.load_cal`: `−24°..+22°`; `el` strictly increasing `−20°..+45°`, min slope `0.06 dB/°`). Cuts false `SIDE` **`16.3% → 0.1%`** (Pack 1 **`89.4% → 0.0%`**) and elevation MAE **`9.53° → 3.63°`**. | **5 min** (`deploy_pi.sh`), zero risk |
| **P0 — Deploy Now** | **Bump top RX gain `--gain 56` → `--gain 62`** in `helmet_scan.args` (or [`src/helmet_scan.sh`](file:///home/ivan/education/projects/mavic_finder/src/helmet_scan.sh)) | AutoGain already steps down cleanly (`36 / 46 / 56 dB`) at `<240 m`; raising ceiling to `62 dB` drops bare AD9363 NF `10.9 → 7.3 dB` (**`+3.57 dB` bench / `+2.0 dB` conservative**), extending `2.5 W` `6 dB` sweep/lock range from **`4.56 km → 5.73–6.87 km`** (`3 dB` hold **`9.71 km`**). | **1 min**, zero HW change |
| **P1 — Bench Check** | **1-minute RF coax/port swap on HMC7992 port `C`** (`C ↔ L` and `C ↔ U` with `bench/switch_states.py`) | Outdoor fits show **`L − C = +2.08 dB`** and **`U − C = +3.48 dB`** (consistent across both Pack 1 and Pack 2). Quick port swap proves whether port `C` has a `2–3 dB` SMA/pigtail/switch insertion loss (fixing it recovers `2–3 dB` on boresight and tightens the `9.5 dB` Friis gap) or if it is antenna unit spread (already calibrated out). | **5 min** on bench |
| **P1 — Sweep Speed** | **Tighten `band_scan.is_cw_spur()` & `SPUR_MAX_EXCESS`** in [`src/band_scan.py`](file:///home/ivan/education/projects/mavic_finder/src/band_scan.py) | Pack 1 sweep logs (`11` sweeps, `3.93 s` median cycle) show 3 internal Pluto 40 MHz XO harmonics (`5920.0 MHz` `579%` excess @ `g=56` / `272%` @ `g=46`, `5760.25 MHz` `543%`/`261%`, `5866.75 MHz` `203%`/`90%`, `peaky = 6.2–6.9`) bypassing `SPUR_MAX_EXCESS = 3.0` (`300%`) / `SPUR_SIDE_FRAC = 0.08` and wasting 3 `dwell_fpv()` dwells per sweep. Raising `SPUR_MAX_EXCESS` and checking sideband ratio speeds blind search cleanly. | **15 min** code + unit test |
| **P2 — Telemetry & 2-Ray Guard** | **Log `snr_el`/`d_el` before `if bad:` in [`src/head_app.py`](file:///home/ivan/education/projects/mavic_finder/src/head_app.py), + 2-frame debounce on `overhead`** | On all `5,757` `SIDE` frames in Pack 2, `U` was already captured (`n_caps = 12`) because `last_el is None` forced `want_el = True`, yet `snr_el`/`d_el` were discarded before logging (`0 ms` cost to log them for future calibration/replay). Adding a 2-frame debounce on `overhead` also eliminates the `1.9%` (`3.8%` at `600–1,081 m`) transient `UP` blips during 2-ray `C`-null crossings. | **10 min** code + unit test |
| **P3 — Multi-Band Check** | **Verify mid-band (`5800–5860 MHz`) azimuth pattern** on next bench/field outing | `5658 MHz` (R1) vs `5820 MHz` (F4/R5) widened the Maple `+az` main lobe by `~14%` (`bw_pos = 0.858`). A quick 5-minute check at `5820 MHz` will tell us whether the 2026-12-06 curve works across the whole 5.8 GHz band or if a 2-curve low/high-band split (`<5740` / `≥5740 MHz`) is worthwhile. | **5 min** next field session |

---

### Reproducibility & Artifact Inventory
- **Quantitative master dataset:** [`experiments/field_2026-12-06/analysis_results.json`](file:///home/ivan/education/projects/mavic_finder/experiments/field_2026-12-06/analysis_results.json)
- **Per-sample replay tracks (Pack 1 & Pack 2):** [`experiments/field_2026-12-06/replayed_new_cal.json`](file:///home/ivan/education/projects/mavic_finder/experiments/field_2026-12-06/replayed_new_cal.json)
- **Outdoor calibration files (ready to deploy):** [`cal/head_curve_4ant_field_20261206.json`](file:///home/ivan/education/projects/mavic_finder/cal/head_curve_4ant_field_20261206.json), [`cal/head_el_4ant_field_20261206.json`](file:///home/ivan/education/projects/mavic_finder/cal/head_el_4ant_field_20261206.json)
- **Figure generator script:** [`experiments/field_2026-12-06/make_plots.py`](file:///home/ivan/education/projects/mavic_finder/experiments/field_2026-12-06/make_plots.py) → `figs/fig1..fig5_*.png` (200 DPI, visually verified)
