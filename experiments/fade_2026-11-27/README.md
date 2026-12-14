# Why the lock's dDB jumps: the FPV level moves with the picture (27 Nov 2026)

Offline only. Question: is the lock's dDB jitter (26 Nov 13:15: step per update median 0.84 dB, 90 % 3.2 dB at ~21 dB SNR)
caused by reading only 6 ms out of every ~79 ms, by the slow Pi, or by something else?

Inputs: Pi lock logs `logs/head_scan_20261126_1314/1324/1335.jsonl` (copied from the Pi 27 Nov, `--lock-ms 6`, cap detail
with twelve 0.5 ms block SNRs per capture), `captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8` (HackRF, 17 s contiguous,
drone disarmed on a desk, static scene), `captures/false_fpv_2026-11-25/a8_ref/raw_first4.npz` (Pluto, A8, room).

## Results

Same-antenna level change vs lag (|change|, median / 90 %, dB):

| lag | field 26 Nov, helmet still | E3 desk (HackRF) |
|---|---|---|
| 0.5 ms (inside a capture) | 0.3–0.4 / 1.0–1.1 | 0.08 / 0.33 |
| 3 ms | 0.6–1.0 / 2.6–3.6 | 0.31 / 1.34 |
| 5–10 ms | 0.8–1.5 / 2.9–4.7 | 0.73–0.82 / 1.5–1.9 |
| 20 / 40 / 80 ms | – | **0.10 / 0.05 / 0.08** |
| 120–250 ms (between reads) | 0.66–0.85 / 1.7–3.6 | – |
| same, helmet moving | 1.2–4.0 / 4.4–8.3 | – |

- E3: the level repeats every 20 ms; the strongest lines in the level series are 50 and 100 Hz (PAL field). The 0.3–8 MHz total
  moves exactly like the 0.3–5 MHz band, so it is not the band edges.
- Field: the change is already as large 3–6 ms apart as 120–500 ms apart, so reading L and R a few ms apart would not help.
- Field az0 − az1 per 0.625 MHz bin (mean over 1300–3000 still pairs) is flat within ±0.2 dB in two runs (±0.7 in 1314):
  both antennas see the same frequency response, so whatever moves the level moves both alike. A capture's level hardly
  follows its spectral centroid (r ≤ 0.19).

dDB error from the picture alone (E3, one antenna, the truth is 0 dB; `schemes.py`), median / 90 % / 99 %:

| scheme | dB |
|---|---|
| now: L 6 ms, R 6 ms ~79 ms later | 0.45 / 1.12 / 1.72 |
| L and R each 20 ms (one PAL field) | 0.08 / 0.51 / 1.59 |
| L and R each 40 ms | 0.07 / 0.33 / 1.54 |
| L/R alternating every 0.25 ms in one 6 ms capture | 0.03 / 0.10 / 0.16 |
| L/R alternating every 0.5 ms in one 6 ms capture | 0.06 / 0.17 / 0.28 |
| L/R alternating every 1 ms in one 6 ms capture | 0.11 / 0.44 / 0.70 |

The field shows 3–5× more variation at 0.5 ms than E3 (cause unknown: props in flight, the A8's VTX?), so the field numbers
will be worse than E3's. Not tested on the helmet yet.

## Scripts

- `fade_lags.py LOG...`: lag table from scan lock logs (blocks inside captures, same antenna between captures, still/moving by IMU rate).
- `raw_fluct.py [e3] [a8]`: lag table and strongest periods from raw I/Q.
- `schemes.py`: the dDB error table above.
- `field_spec.py LOG...`: level against spectral centroid, az0 − az1 response per bin.
