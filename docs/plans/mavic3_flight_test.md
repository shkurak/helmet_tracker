# Mavic 3 O3+ 5.8 GHz flight test

Goal: use one short, authorized Mavic 3 flight to learn whether a passive receiver can **find the active 5.8 GHz link** and obtain a repeatable **bearing toward the aircraft**. Keep aircraft control and flight safety with the pilot. This is receive-only RF observation, not O3+ decoding.

**Receiver status, 10 October:** the 5.8 GHz receive path works. The trimmed 12 mm strip antenna receives a same-room 5745 MHz hotspot's beacons ~12 dB above the noise floor at 20 cm, and ~16–18 dB at 2 m with the powered external LNA ([docs/findings/antenna_5g8.md](../findings/antenna_5g8.md)). The strip antenna is roughly omnidirectional, so it is good for finding the link's channel but not for a bearing sweep. The 9 October whip test ([report](../../experiments/rf_capture_2026-10-09/REPORT.md)) is superseded.

## What to bring

**Minimum for a useful 5.8 GHz test**

- HackRF, USB cable, charged laptop, the external LNA with its power supply, and a **5.8 GHz antenna** with the correct SMA mating connector (the trimmed strip antenna at minimum). A 5.8 GHz omnidirectional antenna is enough for spectrum discovery. A 5.8 GHz patch or small panel antenna is needed for a meaningful manual bearing sweep.
- A way to record the controller screen (built-in recording or a second phone), plus a simple flight/event log and a clock visible to both recordings.
- Short, low-loss 5.8 GHz coax and any *verified* SMA/RP-SMA adapter needed for the antenna. Keep cable length short.

**Useful but optional:** a 10–20 dB SMA attenuator if measuring close to the controller and an RF-tight 5.8 GHz band-pass filter if local 5 GHz traffic is heavy. Use the powered external LNA at 5.8 GHz with the HackRF amp **off**; turning the amp on as well made results worse in bench tests. The available **2.4 GHz filter must be removed** for all 5.8 GHz measurements. The 2.4 GHz Yagi/filter remain useful if the link uses 2.4 GHz; with the LNA at 2.4 GHz, lower the HackRF IF gain to about 16 to avoid clipping.

## Before leaving

1. Ask for the exact aircraft and controller model. Confirm the operator can open **DJI Fly → camera view → ⋯ → Transmission** and show the frequency/channel mode. DJI lists standard Mavic 3 O3+ at **2.400–2.4835** and **5.725–5.850 GHz**; 5.8 GHz availability varies by region. Manual channel selection is supported on standard Mavic 3, but only use a permitted channel that the pilot is comfortable with. Take a screenshot of the displayed setting. If the link stays in Auto, log every reported band/channel change.
2. Connect the 5.8 GHz antenna to HackRF RX. Remove the 2.4 GHz filter; connect and power the external LNA (antenna → LNA → HackRF). Make sure SMA and RP-SMA center contacts actually mate. Never connect the controller RF output directly to HackRF; its documented maximum input is **−5 dBm**.
3. On the laptop, run `hackrf_info` and a brief `hackrf_sweep` trial. Verify a CSV file grows. Both programs are installed in this workspace's environment.
4. Charge everything, make room for files, and synchronize laptop, controller, and phone clocks. Note the antenna type, cable/adapters, HackRF gains, and observer location. Do not change gain during a comparison series.

## Capture commands

Run one command at a time. Make a directory for the session:

```bash
mkdir -p mavic3-flight-$(date +%F)
cd mavic3-flight-$(date +%F)
```

For each stage, save a **5.8 GHz spectrum sweep** with a stage-specific filename. These are receive-only scans; stop with Ctrl-C after roughly 20–30 seconds:

```bash
hackrf_sweep -a 0 -p 0 -l 40 -g 20 -f 5725:5850 -w 1000000 -r 00_ambient_58.csv
```

Replace `00_ambient` with `01_controller_only`, `02_linked_ground`, `03_hover_A`, `04_hover_B`, `05_aircraft_off`, and `06_all_off` as each stage occurs. If 5.8 GHz is absent or the app shows 2.4 GHz, also scan 2.4 GHz with a **2.4 GHz antenna/filter**, saving a separate file. Gains assume the external LNA is in front (as in `rf_scan.py`):

```bash
hackrf_sweep -a 0 -p 0 -l 16 -g 20 -f 2400:2485 -w 1000000 -r 02_linked_ground_24.csv
```

After the active 5.8 GHz region is found, an optional **short fixed-frequency I/Q recording** preserves detail that a sweep may miss. Set the center frequency from the sweep and keep the same gain. This example is **5 seconds at 20 Msps**, about **200 MB**; replace `5785000000` with the observed center frequency:

```bash
hackrf_transfer -a 0 -p 0 -l 40 -g 20 -s 20000000 -f 5785000000 -n 100000000 -r 03_hover_A_5785.iq
```

HackRF sees at most 20 MHz of instantaneous spectrum, so a wide link may be only partly visible in one I/Q recording. `hackrf_sweep` covers the full band over time; its CSV power values are **relative**, not calibrated dBm or a DJI-specific RSSI. If the spectrum shows clipping/false peaks, reduce IF/baseband gain and repeat the entire comparison series with the new fixed settings.

`rf_scan.py` automates the comparison: run `python3 legacy/early_rf_2026-10/rf_scan.py --save-baseline off.json` during stages 0–1, then `python3 legacy/early_rf_2026-10/rf_scan.py --baseline off.json --watch --dwell --png` once the aircraft is linked. It flags sources absent from the baseline as NEW and logs every scan to `logs/scan_log.jsonl`. It stores only its summary and the `--png` waterfalls, so still save a raw `hackrf_sweep` recording per stage. The HackRF serves one program at a time: stop one before starting the other.

## Flight sequence, in priority order

| Stage | Pilot / aircraft | Observer records | Why |
| --- | --- | --- | --- |
| 0. Ambient | Controller and aircraft off | 20–30 s sweep of 5.8; optionally 2.4 | Background traffic and noise. |
| 1. Controller only | Controller on, aircraft off | Same sweep and time mark | Exposes local controller/other-device emissions. |
| 2. Linked on ground | Aircraft on and linked, motors off | Same sweep; screenshot/video of Transmission page and live image | Find active band and candidate occupied frequencies before spending flight time. |
| 3. Optional channel change on ground | If available, pilot changes between two allowed manual 5.8 GHz channels, then picks one for flight | Sweep and screen recording before/after each setting | The spectral feature should move with the displayed channel. Do this **before takeoff**, if the pilot agrees. |
| 4. Stable hover A | Pilot holds a safe, easy-to-see hover for 20–40 s at a known direction from observer | Sweep, controller screen recording, observer video or event log; note bearing, approximate range, altitude, timestamp | Compare linked ground and airborne conditions. |
| 5. Bearing test at hover A | Aircraft holds position; observer stands away from the controller with a 5.8 GHz **directional** antenna | At the identified channel, use the 5-second I/Q command above four times with distinct filenames: facing aircraft → 90° away → controller → aircraft again. Write each angle and time. | Tests whether the same RF feature peaks toward aircraft and repeats. A monopole cannot establish bearing. |
| 6. Hover B, if time | Pilot moves to a second safe position with a clearly different bearing; holds 20–40 s | Repeat sweep and directional sequence with unchanged gains | The power maximum should move with aircraft direction. |
| 7. Shutdown controls | Land; aircraft off while controller stays on, then controller off | Repeat 5.8 sweep at each state | Candidate feature should follow the linked aircraft/controller state, not unrelated Wi-Fi. |

Arrange the observer, controller, and hover points so the controller and aircraft are in **different directions** from the observer. Put the HackRF several metres away from the controller, with clear line of sight to the drone, as the site permits. If they lie in the same direction, a power-only peak cannot distinguish uplink from downlink. Do not ask the pilot to change flight path or link settings mid-flight solely for measurement; the pilot's safe flight plan wins.

Four 5-second I/Q captures take about 800 MB. If time or space is tight, do the aircraft → away → aircraft sequence first and skip the full angular test. Keep the **same center frequency, sample rate, gains, antenna and cable** across all angles; compare the same occupied spectral slice later, excluding the HackRF center-frequency DC artifact. The current Wi-Fi power meter is restricted to 2.4 GHz and should not be used as-is for this 5.8 GHz test.

## Event log (one row per change)

| Local time | Stage/file | Aircraft direction and approximate distance | Controller direction/distance | DJI Fly band, mode, channel | Antenna heading/polarization | HackRF gain | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| | | | | | | | |

Record exact controller and aircraft model, firmware/app version, antenna model, all coax/adapters, and any other nearby 5.8 GHz transmitters. A photo of the physical layout helps reconstruct geometry later.

## What the data can prove

- **5.8 GHz active:** DJI Fly shows a 5.8 GHz setting and a matching occupied region appears in the sweep. If available, a controlled manual-channel change moves it accordingly.
- **Likely Mavic-linked signal:** it appears or changes when the aircraft links, persists during hover, and changes/disappears on shutdown; the screen recording supplies the matching time and live video. This is stronger than one spectrum snapshot.
- **Candidate aircraft bearing:** with a 5.8 GHz directional antenna, the same spectral feature has a repeatable maximum toward hover A and a shifted maximum toward hover B, while controller direction is different.

**Limit:** one HackRF power measurement does not identify packets, separate controller uplink from aircraft downlink, or decode O3+ video. A spectrum peak alone cannot prove “this is the video downlink.” A negative result on 5.8 GHz may simply mean the controller selected 2.4 GHz, the local region disables 5.8 GHz, or the antenna/receiver configuration missed the signal.

## Sources

- [DJI Mavic 3 support and specifications](https://www.dji.com/support/product/mavic-3): O3+ bands, transmission power, manual channel FAQ.
- [DJI help: Transmission page](https://repair.dji.com/help/content?customId=01700006477&lang=en&re=US&spaceId=17).
- [HackRF One hardware specifications](https://hackrf.readthedocs.io/en/stable/hackrf_one.html): frequency range, sample rate, maximum input.
- [HackRF tools and sweep CSV format](https://hackrf.readthedocs.io/en/latest/hackrf_tools.html).
- [HackRF receive gain guidance](https://hackrf.readthedocs.io/en/latest/setting_gain.html).
