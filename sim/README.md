# `sim/` — Offline Physics & Code-in-the-Loop Simulator

Tests hardware choices (antenna splay/tilt, switch isolation, indoor vs outdoor calibration grids) and production software (`src/pluto_snr/pluto_snr.c`, `src/pluto_snr/client.py`, `src/band_scan.py`, `src/head_app.py`, `src/imu_pi.py`) before printing parts, soldering coax, or going to the field.

## Quick Commands

```bash
# Fast offline unit tests (including C DSP bridge, canonical signs, Phase 3A & 3B, ~20 s)
python3 -m unittest discover -s tests -v

# Phase 1: Hardware & RF algorithm sweeps (geometry, HMC7992 isolation, Offset-LO edge cases, real IQ)
python3 -m sim.sweeps
python3 -m sim.sweeps --only geometry
python3 -m sim.sweeps --only isolation
python3 -m sim.sweeps --only offset
python3 -m sim.sweeps --only realiq
python3 -m sim.sweeps --only cal

# Full-stack regression & physics bug-hunter runner (20 scenarios: 8 Phase 2 + 6 Phase 3A + 6 Phase 3B incl. field_r2_open_road)
python3 -m sim.runner                    # all 20 scenarios (--suite all)
python3 -m sim.runner --suite p2         # 8 Phase 2 baseline mission scenarios
python3 -m sim.runner --suite p3a        # 6 Phase 3A physics & hardware bug-hunter scenarios
python3 -m sim.runner --suite p3b        # 6 Phase 3B scenarios (room-cal, quantized OSD, LNA desense, UDP chaos, full scan_lock UI, 6 Dec R2 open-road)
python3 -m sim.runner --only band_scan_multi high_el_and_360_map field_r2_open_road

# Sim-to-Real validation scorecard against 26 Nov & 6 Dec field logs, room cal & GPS benchmark (< 25 s)
python3 -m sim.validate_real
```

## Architecture

| Module | What It Models / Runs |
|---|---|
| `sim/dsp_bridge.py` | Auto-compiles `src/pluto_snr/pluto_snr.c` with `-DPSNR_SHARED_LIB` into `sim/__pycache__/libpluto_snr_dsp.so` and calls the exact C `dsp_run_job()` (`CMD_FPV`, `CMD_FPV_OFF`, `CMD_SPEC`, `CMD_MAVIC`) via `ctypes`. |
| `sim/antennas.py` | Real 2D measured Maple 14 dBi pattern (`cal/head_grid_20261126_0921.json` + wide-angle/backlobe `cal/df_pattern_20261024_1406.json` + rear head shadowing & randomized multi-harmonic diffraction), 3D squinted/tilted array geometry (`inverted_t_array(..., port_order=...)` + active 6 Dec `field_helmet_20261206_array()` in `U,R,L,C` order), and noisy table cal simulation. |
| `sim/signals.py` | Dynamic 20 MS/s PAL composite FM video (realistic chroma/VSYNC + H-sync + VTX ripple + frequency drift), zero-copy real IQ replay (`E3`, `E3_rotA`, `Mavic 3 O3`, `A8`, room clutter), adjacent-channel FPV pilots, 5 ms pulse bursts, and 20 MHz 802.11 OFDM APs. |
| `sim/frontend.py` | 5.8 GHz angle-resolved 3D `GeometricChannel` + `CHANNEL_PRESETS` (`suburban`, `open_field_worn`, `open_field_road_tripod`; 2-ray Fresnel RHCP ground bounce, discrete specular reflectors, diffuse 3D scatterers, steering phases), 3-blade prop AM, banking polarization fade, asymmetric HMC7992 SP4T complex switch leakage, AD9363 18 MHz LPF, thermal noise, DC offset, and 12-bit ADC clipping. |
| `sim/world.py` | 3D trajectories + FSPL link budget (including `PLUTOSKY_R2_5658_LINK`), SO(3) moving helmet pose, high-fidelity 200 Hz `RealBmi160Sim` driving exact production `src/imu_pi.py` `Attitude` filter (neck-pivot accel, walking bob, gyro scale/bias, FIFO drain), and closed-loop pilot controller. |
| `sim/virtual_rx.py` | Drop-in `PlutoSnrScanRx` backend (`sweep_step`, `dwell_fpv`, `dwell_mavic`, `lock_burst`, opt-in `hw_profile="plutosky_r2"` bare-AD9363 NF & gain-step degradation table, `channel_preset`, AD9363 I/Q image, Pluto 40 MHz XO spurs, LNA P1dB desense, Pi/USB timing stalls) plugging directly into `band_scan.py` and `head_app.py`. |
| `sim/room_cal.py` | 1.5 m indoor upside-down calibration table simulator (3D patch parallax, lever-arm spherical distance swing, method-of-images room multipath, servo tilt linkage sag, HMC7992 leakage) feeding exact production `head_app.save_cal` / `save_el_cal` / `load_cal_4ant` / `df_live.load_cal` in an isolated temp dir. |
| `sim/osd_pilot.py` | `VirtualPanel` / `VirtualLine` running exact production `head_app.Osd._format_lock()` (28 cols, 3 rows `U/- /D`, `1.0 s` flash lockouts, scripted CRSF `B1`/`B2` buttons), `OsdQuantizedPilot` reacting ONLY to rendered `(text, col, row)` frames, and `OsdUxMetrics` (`flicker_rate_hz`, `sign_flips`, `el_chatter_hz`, `flash_blind_s`). |
| `sim/udp_loopback.py` | Localhost `127.0.0.1:0` binary-protocol UDP daemon for real `PlutoSnrClient` + `PlutoSnrScanRx` with `VirtualRfSwitch` mid-DMA safety verification and chaos injection (packet drops, `DMA_DONE` reordering, stale packets, Pluto USB/Ethernet disconnect windows). |
| `sim/validate_real.py` | Sim-to-Real scorecard comparing matched simulations against real 26 Nov field logs (`logs/head_scan_20261126_*.jsonl`), real room cal (`cal/head_grid_20261126_0921.json`), real Pluto/HackRF IQ captures, and Check 6 (6 Dec 2026 4-antenna GPS-grounded Pack 2 2-ray road null, open-field jitter/SNR@100m, and AD9363 gain-step NF). |
| `sim/sweeps.py` | Phase 1 hardware & RF parameter sweeps. |
| `sim/runner.py` | Automated pass/fail mission regression & bug-hunter runner (`--suite all|p2|p3a|p3b`). |
| `sim/missions_p3b.py` | `MavicHoppingSignal`, `RcUplinkBurstSignal`, and the 5 Phase 3B scenarios (including zero-duplication `scen_scan_lock_full_ui` running exact `head_app.scan_lock()`). |

## Canonical Signs (Matching `AGENTS.md`)
- World & helmet azimuth `az_deg`: **`+` = target to the LEFT** (`head_app` internal bearing).
- Helmet `heading_deg` (BMI160): **`+` = helmet turned RIGHT** (`az_helmet = wrap180(az_world + heading_deg)`).
- Helmet `pitch_deg` (BMI160): **`+` = nose UP** (`el_helmet = el_world - pitch_deg`).
- Elevation `el_deg`: **`+` = target ABOVE helmet front**.
- Rendered goggles OSD (`Osd._format_lock`, `SHOW_SIGN = -1`): **`+` / `>` = turn RIGHT**, **`-` / `<` = turn LEFT**.
