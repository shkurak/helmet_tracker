# Retuning the "4G" antenna for 5.8 GHz: measurement log

Date: 2026-10-10

## Setup

| Item | Value |
|---|---|
| Receiver | HackRF One (fw n_250816), fixed in place, antenna mounted directly on the SMA port (horizontal) |
| Gain | LNA 40 dB, VGA 20 dB, amp off. No ADC clipping. |
| Capture | 5745 MHz (ch149, primary 20 MHz of the 80 MHz channel), 20 MS/s, 2 s idle + 2 s with traffic |
| Signal source | Galaxy S24 FE hotspot "connection", ch149, 80 MHz wide (centre 5775 MHz), ~20 cm away, standing on its long edge, broadside to the antenna |
| Client | Laptop (wlp42s0), position fixed. Its link RSSI is logged as a check that the setup hasn't moved. |
| Antenna | SMA "4G" strip dipole: 26 mm strip (9 mm × 1 mm narrow + 17 mm × 5 mm wide), cut from the tip of the wide section |

## Method (`wifi_measure.py`)

The script removes the DC offset and computes in-band power per 3.2 µs block (64-point FFT, ±0.7–8.5 MHz).
It takes the noise floor as the median of the idle capture and reports levels in dB above that floor.

- **Primary metric: beacon level.** The phone sends a ~380 µs beacon every 102.4 ms at fixed power and the lowest rate.
  Frames 250–700 µs long and spaced n×102.4 ms apart are detected as beacons, and their median level is reported.
  Repeatability: ±0.1–0.2 dB. Expect 19–20 beacons in 2 s.
- **Traffic check:** a real download (proof.ovh.net) while capturing. Airtime, frame count and p99 should rise.
  The script logs the download rate from the interface's RX counters and warns if it is below 2 Mbit/s.
- **Setup check:** the laptop's link RSSI. If it moves by more than ~2 dB, the geometry changed and results can't be compared.

## Review: bugs found and fixed

1. **There was no traffic in any run before `cut_6mm_v2c`.** The Cloudflare URL returns HTTP 403, and the phone doesn't answer ping.
   The "traffic" captures therefore contained only the laptop's outgoing ping frames, which measured the laptop's signal, not the phone's.
   Fixed by switching to an OVH URL and logging the measured throughput.
2. Next, curl rejected `--max-time 8.0` (it wants an integer) and silently didn't run. Fixed.
3. **The old "idle frame level" metric was unstable.** It mixed beacons (~11 dB) with short frames near the 6 dB threshold,
   so it jumped between 6.8 and 11.4 dB for the same antenna. It was replaced by the beacon detector.
4. Added checks that the laptop is connected on the measured frequency and that the HackRF returned samples.
   This catches the hotspot switching off or SDR++ holding the device.

## Traffic ↔ signal correlation (verified)

Continuous 10 s capture with the download on during 2–4 s and 6–8 s:

| Period | busy % (per 250 ms) | p99 above floor | frames / 250 ms |
|---|---|---|---|
| download off | 0.3–0.6 | 2.0–2.5 dB | 2–19 |
| download on (11 Mbit/s) | 0.9–3.6 | 5.7–7.3 dB | 39–216 |
| second download (stalled after 0.75 s, 5 Mbit/s) | 3.2–3.4, then idle | 6.9 dB, then idle | 225–252, then idle |

Activity follows the download within the 250 ms resolution and drops back to idle as soon as it stops.
Idle frames include ~380 µs beacons at exactly 102.4 ms spacing (the phone), plus short management/ACK frames.

Data frames during traffic come in about 5 dB below the beacons (≈6.5 vs ≈11.2 dB). This is expected:
data goes out as 80 MHz frames (VHT MCS9), so the same power is spread over 4× the bandwidth, and a 20 MHz capture sees about 6 dB less.
Beacons are 20 MHz, so they make the cleaner metric.

## Results

Runs before `cut_6mm_v2c` used the old metrics, with ping-only "traffic" (laptop frames).
The idle frame level was roughly the beacon level when beacons made up most of the idle frames
(at 6 mm: old 11.1–11.5 dB vs beacon 11.2 dB).

| Antenna | Idle frame level (old) | Beacon level (new) | Laptop-frame peak (old "traffic") | Laptop link | Notes |
|---|---|---|---|---|---|
| uncut (baseline v3) | 13.6 dB | — | 15.3 dB | −53 dBm | |
| −5 mm | 12.0 dB | — | 13.2 dB | −57 dBm | Phone was recharged and moved; laptop link −4 dB, so not a clean comparison |
| −6 mm | 11.3 dB | — | 12.4 dB | −57/−58 dBm | Same setup as −5 mm |
| −6 mm (fixed script) | — | **11.2 dB** (±0.1, 19–20 beacons) | — | −56/−58 dBm | Traffic 18–32 Mbit/s: busy 2.2–3.9 %, p99 6.7–6.9 dB, frames 1100–2080 |

Raw data: `antenna_log.jsonl` (one JSON row per run).

## Conclusions

- The HackRF with this antenna does receive the 5.8 GHz Wi-Fi: beacons arrive about 11 dB above the noise floor,
  and traffic clearly shows up when it's generated.
- Trimming hasn't helped. −5 mm → −6 mm was a clean comparison and lost ~0.7–0.9 dB on both sources (phone and laptop).
  The uncut → −5 mm drop (~1.6 dB) is mixed up with the phone being moved.
- The reference for further cuts is now **beacon level 11.2 dB** at a laptop link of about −57 dBm.

## Length analysis (strip now 20.5 mm = 9 mm narrow + 11.5 mm wide)

- "4G" on an antenna usually means LTE (≈700–2700 MHz), not 4 GHz. A 26 mm wide strip is about λ/4 at ~2.6 GHz (LTE band 7),
  which fits that reading.
- At 5.8 GHz (λ = 51.7 mm), 26 mm ≈ 0.5λ, which is near the antiresonance (high impedance, poor match).
  For a wide strip the end effect pulls the antiresonance below 0.5λ, to roughly 0.40–0.45λ ≈ 20–23 mm.
  So the cuts so far have probably moved the strip *towards* the worst mismatch, which fits the measured drops.
- The useful target is the λ/4 resonance: ~12.9 mm physical, less for a wide strip. The thin 9 mm section adds series
  inductance, which shortens it further. Estimate: **~11–13 mm total strip**, i.e. only ~2–4 mm of the wide section left.
  The level should keep falling or stay flat for a while and then rise as the strip approaches that length.
- This is theory only. The resonance hasn't been measured, and the ground side (base + HackRF body) is unknown.

## Trimming series (beacon level, fixed script)

Strip length = narrow (9 mm) + remaining wide section, measured from the cylinder.

| Strip length | Beacon level (median) | Runs | Laptop link | Traffic p99 | Traffic busy % |
|---|---|---|---|---|---|
| 20.5 mm | 11.2 dB | 9 | −58 dBm | 6.7–6.9 dB | 2.2–3.9 |
| 19 mm | 11.0 dB | 3 | −59 dBm | 6.6–6.9 dB | 2.6–2.7 |
| 18 mm | 10.3 dB | 3 | −58 dBm | 6.1–6.2 dB | 1.1–1.3 |
| 16 mm | 10.8 dB | 3 | −58 dBm | 6.5–6.7 dB | 2.0–2.2 |
| 15 mm | 11.0 dB | 3 | −58 dBm | 6.6–6.8 dB | 1.9–3.4 |
| 14 mm | 11.2 dB | 6 | −58 dBm | 6.0–6.9 dB | 1.0–3.2 |
| 13 mm | **12.4 dB** | 4 | −56/−58 dBm | 7.6–7.8 dB | 4.0–7.7 |
| 12.5 mm | **12.2 dB** | 4 | −54…−60 dBm | 7.2–7.9 dB | 3.1–6.9 |
| 12 mm | **12.4 dB** | 4 | −57…−59 dBm | 7.5–9.3 dB | 3.6–8.7 |

The worst match is at ~18 mm. There's a clear gain at 13 mm (+1.2 dB over 14 mm, +2.1 dB over the 18 mm minimum),
consistent with approaching the λ/4 resonance. 12.5 mm is the same as 13 mm within the spread (−0.2 dB),
12 mm gives the same again (12.4 dB), so the peak is a flat plateau from 12 to 13 mm.
**Final length: 12 mm** (9 mm narrow + 3 mm wide).

Final result: +1.0 dB over 20.5 mm and +2 dB over the 18 mm minimum. Whether it beats the *uncut* antenna isn't known:
the uncut value (13.6 dB) was measured with the old metric, and the phone was moved afterwards, so it isn't comparable.

## Next steps

- If the antenna isn't needed for LTE/2.4 GHz any more: cut in 2 mm steps down to ~14 mm total strip, then 1 mm steps
  to ~11 mm, measuring after each step. Expect the level to get worse before it gets better. Keep the length that gives the best beacon level.
- If you want to keep it as a 2.4 GHz/LTE antenna: stop now.
- A purpose-built 5.8 GHz antenna (FPV SMA, or a dual-band 2.4/5 GHz one with an RP-SMA → SMA adapter) is the real fix.
  Measure it with the same script and setup for a direct comparison.
- Run: `for i in 1 2 3; do python3 wifi_measure.py --label <name>_$i | tail -5; done` (stop the SDR++ source first).

## External LNA test (WYDZ-LNA-10M-6GHz, 20 dB)

Chain: trimmed 12 mm antenna → LNA (own power) → HackRF. Phone **~2 m** from the antenna (the trimming series was at ~20 cm).
The antenna had also been rotated and re-mounted.

| Condition (5745 MHz, LNA 40 / VGA 20) | Folded beacon | Beacon level | Traffic p99 | Floor |
|---|---|---|---|---|
| No LNA | 0.7–2.1 dB | not detectable (each beacon below the noise) | 9.1–9.3 dB | −25.4 dBFS |
| LNA connected, **unpowered** | 1.4–2.5 dB | not detectable | 2.3–3.0 dB | −25.4 dBFS |
| **LNA powered**, HackRF amp off | 15.8–17.2 dB | **16.0–17.8 dB** | 17.1–19.9 dB | −24.8 dBFS |
| LNA powered + HackRF amp on | 10.6–18.7 dB | 12.6–15.0 dB | 10.8–16.3 dB | −21.0 / −27.3 dBFS |

- The powered LNA takes the phone's beacons from below the noise to about 16–18 dB above it, an improvement of roughly 15–25 dB.
  The HackRF's own noise at 5.8 GHz is high, so nearly all of the LNA's gain shows up as better signal-to-noise.
- Unpowered, the LNA loses about 22 dB (ARTEM at 2.4 GHz: 31 → 9 dB).
- 2.4 GHz with the powered LNA: ARTEM 31 → 42 dB, but with 2% clipping at LNA 24. Use a lower HackRF `-l` (about 16) at 2.4 GHz.
- Repeat with the same setup (old antenna + LNA, phone at 2 m): beacons 15.2–15.8 dB, folded 15.2–15.5 dB,
  consistent with the first LNA run within ~1 dB.
- Compared with the trimming series (12.4 dB at ~20 cm, no LNA): 10× the distance should cost about 20 dB in free space,
  yet the level is now ~3 dB *higher*, so the LNA is worth roughly +20–25 dB of signal-to-noise. This is approximate:
  indoor reflections and the antenna re-mounting add uncertainty.
- Turning on the HackRF amp as well makes things worse (more noise and false activity, lower beacon level). Keep it **off**.
