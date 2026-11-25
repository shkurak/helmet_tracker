# False FPV entries next to the Mavic (25 Nov 2026)

Helmet scan (`head_app scan`, RF switches) listed FPV sources at 5785–5805 MHz that were not there. A DJI Mavic was
on in the room, an analog FPV on A8 (5725), and a friend's drone on E8 (5945, outside the scan since 5925).
In tonight's logs (`logs/head_scan_20261125_2156` … `_2224`) these entries had one antenna at ~0 dB and dDB between −14
and −41 dB, or none. The real FPVs were seen on both antennas (21–32 dB) with a steady dDB.

## Captures

Pi + Pluto, RX1 through the switches, gain 56, 20 MS/s, 12 ms per capture, az0 then az1 (~0.3 s apart), 30 pairs per
frequency. The `helmet-scan` service was stopped. Script: `false_fpv_cap.py`.

- `features.jsonl`: 5797.9 and 5805.0 (false-entry frequencies) and 5725.0. The A8 FPV was **off** during this one
  (~22:45–22:51), so its 5725 rows are empty band.
- `a8_ref/features.jsonl`: 5725.0 again, with the FPV on (22:52).
- Each row has the whole-capture band SNR (`df_live.measure_band`, 0.3–5 MHz vs 7.5–9.5 MHz; empty band reads
  ~1.4–2 dB), the band SNR of each of its twelve 1 ms blocks, the CP contrast and the power.
- `raw_first4.npz` (both folders): the first 4 pairs of each frequency as int16 I/Q (×2048). **Not in git** (18 MB):
  on the laptop and on the Pi (`~/mavic_finder/captures/false_fpv_2026-11-25/`). `steady_check.py`'s noise test needs
  `a8_ref/raw_first4.npz`.

## Result

| | A8 FPV | 5797.9 / 5805 |
|---|---|---|
| captures ≥ 6 dB band SNR | 60 / 60, both antennas | 33–63 % |
| 1 ms blocks within 3 dB of the capture's SNR (captures ≥ 6 dB) | 100 % (min 1.00) | 17–21 % (max 0.50) |
| one capture's blocks, dB | `33 32 33 34 35 35 35 37 36 36 37 35` | `2 2 2 4 17 2 2 2 2 2 2 2` |
| CP contrast | — | median 1–2 (max 7.8) |

The false entries are **bursts of ≤ 1 ms**, a few per 12 ms (Wi-Fi or the Mavic's RC packets: not identified). Analog
FPV video is on all the time. With noise added to the A8 captures down to 6 dB band SNR (the listing threshold) its
blocks stay 12 / 12 lit (`steady_check.py`).

**Fix** (`band_scan.steady()`, `STEADY = 0.75`): an FPV candidate counts as FPV only if at least 9 of the 12 blocks of
its dwell capture (the stronger antenna) are within 3 dB of the whole capture's band SNR; otherwise it is `"burst"`,
logged but not listed. On the Pi afterwards (`logs/head_scan_20261125_2255.jsonl`, 12 sweeps), A8 scored 1.0 every
sweep, and three bursts were rejected: 5745 (15 dB, 0.33 and 0.58) and 5797 (10 dB, 0.17). The old code had listed 5745
just before the restart.
