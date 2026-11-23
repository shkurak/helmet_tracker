# Mavic 3 video link: first detection

Date: 2026-10-13, 13:24–13:54. Indoors, drone on the ground a few metres from the antenna, DJI Fly showing live video.

![summary](../../captures/rf_scans/20261013_mavic_link_summary.png)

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
| 13:24 | Chain check and 5-scan baseline, drone off (`captures/rf_scans/base_5g8.json`, `captures/rf_scans/20261013_132456_5g8.*`). The LNA turned out to be **unpowered**. |
| 13:26 | Drone on, live video. Nothing in 5.7–5.9 GHz (averaged spectrum = baseline ±0.5 dB). 2.4 GHz through the 5.8 filter showed only HackRF spurs at 2420/2440/2480 MHz. |
| ~13:28 | LNA powered. A flat 20 MHz block appears at 5810.5–5828.5 MHz (`captures/rf_scans/20261013_mavic_on_lna_5g8.npz`). |
| 13:29 | The block vanished for ~1 min: the LNA's powerbank turned itself off (low-current auto-off). |
| 13:30–13:32 | Back. Three 1 s IQ captures: present in 100% of 10 ms windows, 40% duty, 10 ms frame. |
| 13:43 | 5 s IQ recording, `captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8` (200 MB, not in git; metadata in the `.json` beside it). |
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
python3 legacy/early_rf_2026-10/rf_scan.py --bands 5g8 ...                               # single-sweep source finder (5g8 = 5700-5900 MHz)
python3 legacy/early_rf_2026-10/mavic_watch.py --save-baseline captures/rf_scans/base_5g8_mean.npz         # drone OFF, LNA ON
python3 legacy/early_rf_2026-10/mavic_watch.py --baseline captures/rf_scans/base_5g8_mean.npz > logs/x.log # averaged detector, one line per ~4 s pass
tail -n +1 -F logs/x.log | python3 -u legacy/early_rf_2026-10/link_tracker.py            # prints only LINK / LOST channel changes
hackrf_transfer -r rec.cs8 -f 5819500000 -s 20000000 -b 20000000 -n 100000000 -l 40 -g 20 -a 0   # 5 s IQ
inspectrum rec.cs8                                               # view frames, sample rate 20e6
```

Note: `captures/rf_scans/base_5g8_mean.npz` was made from the 13:24 baseline (drone off, **LNA unpowered**).
Re-take it with the LNA on before the next session.

## Files

- `logs/mavic_watch.log`: the `rf_scan.py` watch (13:25–13:28).
- `logs/mavic_watch2.log`: the first averaged watch (13:30–13:32).
- `logs/mavic_watch_long.log`: the long track (13:49–13:54).
- `logs/mavic_watch.jsonl`: the averaged detector's regions as JSON, one row per pass.
- `captures/rf_scans/20261013_*`: sweeps (raw `.npz`), waterfalls, and the summary figure.
- `logs/scan_log.jsonl`: all `rf_scan.py` results.
- `captures/mavic_2026-10-13/*.json`: IQ recording metadata. The `.cs8` itself stays local.

## Signal structure for SNR without decoding (20 Nov 2026)

Blind analysis of `captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8` (first 0.2–1 s), scripts were ad hoc in the
session scratchpad.

- **LTE numerology OFDM.**
  - The lag-correlation peak is at **1333 samples = 66.7 µs**, so the subcarriers are 15 kHz apart.
  - The CP-correlation peaks come every **1424–1431 samples (71.4 µs, LTE symbol)**, which gives a CP of about 94 samples (4.7 µs).
  - Sliding the CP correlation over 60/94/120 samples gives a 99.9th-percentile ρ of 0.89/0.84/0.75.
  - At the symbol peaks the median ρ is 0.81.
- **Repeating symbols: they don't make a fixed template.**
  - Over 0.25 s, some 1333-sample windows match the same spot one frame later at 0.8–0.9 (8 spots per frame).
  - Tracked over the whole 5 s, the content changes in epochs. Up to frame 54 the period is a steady 199997.31
    samples (+15.5 ppm against the HackRF), and the symbols match frame 0 at 0.65–0.89.
  - At frame 55 the frame timing jumps by −196 samples, and at frame 181 by −236. After that the old symbol matches
    only at about 0.3, and even neighbouring frames often stop matching.
  - Different symbols in one frame also get different phases from frame to frame, so averaging whole frames cancels them.
  - **Conclusion:** a template learned once goes stale within about 0.5 s. A matched filter would need learning on the fly, so it's dropped for now.
- **The cyclic prefix is the stable feature: CP correlation folded over the 0.5 ms slot.**
  - Per channel: c[n] = x[n]·x*[n+1333], folded modulo the slot (10000 samples), then summed over a 94-sample window.
  - Pick the 7 symbol bumps on the sum of both channels. Their phase depends only on the frequency offset, the same
    in both channels and all symbols, so they add coherently.
  - Subtract the flat background, the mean away from the bumps.
  - **Per channel:** signal = |Σ bumps|, and dDB = the ratio of these between the channels.
  - **Detection:** contrast = |Σ bumps| / (√7 · rms of the background).
  - **Cost:** one complex multiply per sample plus a bincount: cheaper than the band FFTs.
- **Test, 20 Nov** (`experiments/mavic_snr_2026-11-20/test_snr.py`, output `test_snr.out`):
  - 12 ms pieces of the recording on two simulated channels, RX2 = RX1 − 6 dB, independent noise added.
  - 40 pieces per point; detection threshold = 99th percentile on pure noise.
  - SNR = in-burst signal over noise on RX1 (the recording itself is 11.7 dB).

  | in-burst SNR | band (head_app --band) | burst (measure_wideband) | CP contrast |
  |---|---|---|---|
  | +10 dB | reads +0.3 dB, dDB +4.6 | 100 %, dDB +6.0 | 100 %, dDB +6.0 |
  | 0 dB | reads +0.2 dB, dDB ±2.8 | 60 % | 100 %, dDB +6.0 sd 0.3 |
  | −5 dB | useless | 0 % | **100 %, dDB +5.7 sd 0.9** |
  | −8 dB | useless | 0 % | 50 %, dDB biased to +3.5 |
  | −10 dB | useless | 0 % | 0 % |

  - **SNR scale:** CP SNR reads low, by ~7 dB at +10 and ~4.5 dB at −5. Use it as a relative number, or add the offset.
  - **FPV alone** (E3 500 mW recording, 0 to +30 dB over noise): band triggers 100 %, plain CP (ρ) 75–95 %.
    **CP contrast: 0 % at all levels.** Analog PAL video correlates at ~1 line (64 µs ≈ 1280 samples), but flat along
    the slot, not in 7 bumps.
  - **Co-channel FPV from the other side** (FPV dDB −6, Mavic +6):
    - band and plain CP measure the FPV.
    - CP contrast reports "no Mavic" when the FPV is ≥ 10 dB over noise.
    - At Mavic +5 dB with the FPV at 0 dB, it detects 75 % but only 48 % of readings are within 2 dB.
    - So a co-channel FPV of similar or higher power masks the Mavic, but doesn't give a wrong Mavic bearing.
      Analog channels that overlap 5810–5828: F5 5820, R5 5806, A4 5805.
- **In `head_app.py` (20 Nov):** `--mavic` (`DF.measure_cp`) for the fixed and cal modes.
  - **Gate:** "seen" = contrast ≥ `--cp-thr` (default 5).
  - **Logged:** `contrast` and `cfo_hz` (the frequency offset, modulo 15 kHz).
  - **OLED/OSD:** shows `c <contrast>`.
  - **Offline check on the recording:**

    | Case | Seen | dDB |
    |---|---|---|
    | Mavic +10 / 0 / −5 / −8 dB | 100 / 100 / 100 / 37 % | +6.0 / +6.2 / +5.5 / +4.0 (true +6) |
    | Noise only | 0 % | |
    | FPV alone | 0 % | |

  - **Speed:** 6 ms per 12 ms capture on the laptop.
  - **Recording's frequency offset:** read as about 3.27 kHz (HackRF vs drone).
  - **Not run on the Pi or the Pluto yet.**
- **Next:**
  - Use the Pluto's own clock for the slot (10000 nominal; a ±25 ppm error smears the bump by ~6 samples over 12 ms: fine).
  - Check with a second recording (in flight, other drone, 10 MHz mode).

## To-do

- [ ] **Sum the CP bumps over several captures to get below −5 dB** (user, 20 Nov 2026).
  - Today each 12 ms capture stands alone: 100 % detection at −5 dB in-burst SNR, 50 % at −8, 0 % at −10.
  - Idea: the bump phase depends only on the drone–Pluto frequency offset, which is stable. So the 7-bump sums can
    be added as phasors over N captures, after re-picking the bumps in each one (the slot timing differs per capture).
    Ideal gain is 10·log10(N), so N = 4 gives about +6 dB.
  - If the phase drifts between captures, add the magnitudes instead (less gain), or take longer captures (24 ms).
  - Test offline first with `experiments/mavic_snr_2026-11-20/test_snr.py` (consecutive pieces, −8…−15 dB).
