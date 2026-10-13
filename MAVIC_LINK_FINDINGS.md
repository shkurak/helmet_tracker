# Mavic 3 video link: first detection

Date: 2026-10-13, 13:24–13:54. Indoors, drone on the ground a few metres from the antenna, DJI Fly showing live video.

![summary](scans/20261013_mavic_link_summary.png)

## Summary

- The Mavic 3 (O3+, region **Ukraine**) transmits its video link on **5.8 GHz**: a 20 MHz channel from
  **5810.5 to 5828.5 MHz, centre ≈ 5819.5 MHz**. This is between the Wi-Fi channel centres (5805/5825).
- It stayed on this channel for the whole session (~25 min, tracked continuously 13:49–13:54). It never hopped.
  Sometimes only the lower half (5810–5820 MHz) was lit, which is probably O3 dropping to a 10 MHz width.
- It's weak in this setup: **+7–9 dB** over the noise floor in averaged sweeps, and 12–14 dB per burst in IQ.
  The patch antenna's orientation was not optimised.
- Time structure (IQ recording at 5819.5 MHz):
  - **TDD, not a constant carrier.** About **40% airtime**, in bursts of 1–2 ms that start on a 1 ms grid.
  - Strict **10 ms frame**: the timing repeats almost exactly at 10 ms (0.86–0.88) and 20 ms (0.91).
  - Present in 100% of 10 ms windows, so for bearing it acts as a continuous source once power is averaged over ≥10 ms.
- Two transmitters share the channel:

  | Group | Level | Burst length | Rate | Airtime | Interpretation |
  |---|---|---|---|---|---|
  | A | 12–14 dB | ~1 ms (p10 45 µs, p90 2 ms) | ~350/s | 39.8% | video downlink (bulk of traffic) |
  | B | 17–19 dB | 38 µs | ~24/s, spaced 30–60 ms (multiples of 10 ms) | 0.2% | short control/telemetry slots, probably the RC (closer to the antenna) |

  Which group is the drone and which the RC was **not verified**. Moving the RC away from the antenna would settle it.

## Setup

| Item | Value |
|---|---|
| Chain | patch antenna → 5.8 GHz band-pass filter → WYDZ-LNA-10M-6GHz (20 dB, own power) → HackRF One |
| HackRF | `-l 40 -g 20`, amp **off**, bias-T off |
| Sweep | `hackrf_sweep -f 5700:5900 -w 500000`, 150–300 sweeps averaged in linear power |
| IQ | 20 MS/s at 5819.5 MHz, 20 MHz baseband filter |

## Timeline

| Time | Event |
|---|---|
| 13:24 | Chain check and 5-scan baseline, drone off (`base_5g8.json`, `scans/20261013_132456_5g8.*`). The LNA turned out to be **unpowered**. |
| 13:26 | Drone on, live video. Nothing in 5.7–5.9 GHz (averaged spectrum = baseline ±0.5 dB). 2.4 GHz through the 5.8 filter showed only HackRF spurs at 2420/2440/2480 MHz. |
| ~13:28 | LNA powered. A flat 20 MHz block appears at 5810.5–5828.5 MHz (`scans/20261013_mavic_on_lna_5g8.npz`). |
| 13:29 | The block vanished for ~1 min: the LNA's powerbank turned itself off (low-current auto-off). |
| 13:30–13:32 | Back. Three 1 s IQ captures: present in 100% of 10 ms windows, 40% duty, 10 ms frame. |
| 13:43 | 5 s IQ recording, `recordings/mavic_5819M5_20Msps_20261013_134317.cs8` (200 MB, not in git; metadata in the `.json` beside it). |
| 13:46–13:48 | Checks on request: still on 5810–5829 MHz, +7–8 dB. The "only control" look in SDR++ is the TDD structure. |
| 13:49–13:54 | Continuous tracking (`logs/mavic_watch_long.log`, 87 passes): always 5810–5830 MHz, level fell from +7–9 to +4–5 dB at the end (drone/antenna moved or 10 MHz mode). |

## Lessons

- **Check that the LNA is powered** before trusting "nothing found". Without power it loses ~22 dB, and the link drops
  into the noise. The sweep noise floor barely changes either way, so the floor can't be used as a check.
  The powerbank shuts off at the LNA's low current: use one with an always-on mode, or power it from the laptop's USB.
- **The single-sweep detector in `rf_scan.py` misses this link.** At +7 dB it breaks into 1–3 MHz fragments that
  look like noise. Averaging 150+ sweeps against a baseline (`mavic_watch.py`) finds it reliably as one 18–20 MHz block.
  Wi-Fi traffic can also produce 8–18 MHz regions in single passes, but only briefly. Requiring the block to persist (`link_tracker.py`) filters those out.
- In the SDR++ waterfall, the link looks like rapid 20 MHz-wide flashes, not a solid stripe. FFT averaging/smoothing
  shows it as a steady plateau.
- Still needed:
  - Proof by switching the drone off and on (the block should vanish and return).
  - Identifying the RC vs drone groups.
  - A fresh baseline taken with the LNA powered.
- If the region setting or the drone moves the link to 2.4 GHz, the 5.8 GHz filter hides it. Remove the filter and scan `2g4`.

## Tools

```
python3 rf_scan.py --bands 5g8 ...                               # single-sweep source finder (5g8 = 5700-5900 MHz)
python3 mavic_watch.py --save-baseline base_5g8_mean.npz         # drone OFF, LNA ON
python3 mavic_watch.py --baseline base_5g8_mean.npz > logs/x.log # averaged detector, one line per ~4 s pass
tail -n +1 -F logs/x.log | python3 -u link_tracker.py            # prints only LINK / LOST channel changes
hackrf_transfer -r rec.cs8 -f 5819500000 -s 20000000 -b 20000000 -n 100000000 -l 40 -g 20 -a 0   # 5 s IQ
inspectrum rec.cs8                                               # view frames, sample rate 20e6
```

Note: `base_5g8_mean.npz` was made from the 13:24 baseline (drone off, **LNA unpowered**).
Re-take it with the LNA on before the next session.

## Files

- `logs/mavic_watch.log`: the `rf_scan.py` watch (13:25–13:28).
- `logs/mavic_watch2.log`: the first averaged watch (13:30–13:32).
- `logs/mavic_watch_long.log`: the long track (13:49–13:54).
- `logs/mavic_watch.jsonl`: the averaged detector's regions as JSON, one row per pass.
- `scans/20261013_*`: sweeps (raw `.npz`), waterfalls, and the summary figure.
- `scan_log.jsonl`: all `rf_scan.py` results.
- `recordings/*.json`: IQ recording metadata. The `.cs8` itself stays local.
