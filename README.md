# GPS-Independent Drone Bearing Indicator

This project aims to help an FPV pilot keep a goggle-mounted directional antenna pointed toward their drone without GPS or drone telemetry. A cue over the live goggle video should show which way to turn the head for a stronger radio link, like the directional hit indicator in Counter-Strike. The first drone link is **5.8 GHz analog video**; **DJI Mavic 3** is the second target. The pilot will use **analog goggles**, with the cue inserted into an analog video feed for both links. A gyroscope and accelerometer on the goggles are candidates for tracking head movement. The long-term goal is a lightweight field device.

## Video path

- Analog FPV: analog video receiver → cue insertion → analog goggles.
- Digital drone link: compatible receiver/controller decodes the radio link → accessible digital video output → digital-to-analog video converter → the same cue insertion → analog goggles.

The converter handles decoded video, not the raw digital radio signal. This shares the display hardware; bearing detection remains specific to each radio link. The exact Mavic 3 controller/output and the goggles' analog video input remain to be selected.

## Hardware on hand

- HackRF
- 2.4 GHz directional Wi-Fi Yagi antenna (30° beam width)
- External LNA, WYDZ-LNA-10M-6GHz (20 dB, separately powered)
- 2.4 GHz band-pass filter
- "4G" SMA strip antenna trimmed to 12 mm for 5.8 GHz (omnidirectional; see [docs/findings/antenna_5g8.md](docs/findings/antenna_5g8.md))

The 2.4 GHz antenna and filter are for the first Wi-Fi access-point experiment. The trimmed strip antenna plus the powered LNA receive 5.8 GHz well enough to find a channel, but the analog 5.8 GHz prototype still needs directional 5.8 GHz antennas and a receiver.

## Files

| File | Purpose |
| --- | --- |
| [docs/research.md](docs/research.md) | Prior art, project decisions, risks and the test sequence |
| [docs/plans/mavic3_flight_test.md](docs/plans/mavic3_flight_test.md) | Plan for the Mavic 3 5.8 GHz flight test |
| [docs/hardware/plutosky_setup.md](docs/hardware/plutosky_setup.md) | Wiring, calibration and test setups for the two-channel PlutoSky R2 receiver |
| [docs/findings/antenna_5g8.md](docs/findings/antenna_5g8.md) | 5.8 GHz antenna trimming and external LNA measurements |
| [experiments/rf_capture_2026-10-09/REPORT.md](experiments/rf_capture_2026-10-09/REPORT.md) | First HackRF receive check with a whip (5.8 GHz part superseded) |
| `experiments/wifi_bearing_meter.py` | Live 2.4 GHz channel power meter for the Yagi AP test (below) |
| `rf_scan.py` | Finds RF sources in the 2.4/5 GHz bands, with drone-off baseline comparison; logs to `logs/scan_log.jsonl`, waterfalls in `captures/rf_scans/` |
| `wifi_measure.py` | Beacon-level measurement of one AP, for comparing antennas; logs to `logs/antenna_log.jsonl` |
| `beacon_live.py` | Live beacon level while positioning an antenna |
| `ap_beacons.py` | Separates APs sharing one channel by beacon timing and reports each AP's level; logs to `logs/ap_log.jsonl` |

Python dependencies: `python3 -m pip install -r requirements.txt`. All tools need `hackrf_transfer`/`hackrf_sweep` on `PATH`, and the HackRF must not be held by SDR++ or another program.

## First step

Test whether the antenna and HackRF can reliably indicate direction using a stationary Wi-Fi access point instead of a drone. Rotate the antenna, compare received signal strength at different angles, and check whether the strongest reading consistently points toward the access point.

### Live Wi-Fi channel power meter

The receive-only [meter](experiments/wifi_bearing_meter.py) reads 20 Msps of HackRF I/Q data centered on one 2.4 GHz Wi-Fi channel. It updates ten times per second and shows **heat 0–100**, burst power and floor power. A higher burst value (less negative dBFS) means stronger received RF energy with the same frequency, antenna and gain. It is **not calibrated dBm or access-point RSSI**: HackRF does not decode the Wi-Fi frames, so other transmitters on the channel also count.

Requirements: Python 3 with NumPy and `hackrf_transfer` on `PATH`. Automatic channel lookup also needs a Wi-Fi adapter managed by NetworkManager (`nmcli`). Install the Python dependency with `python3 -m pip install -r requirements.txt` if needed. Connect the Yagi to the HackRF RX port. Start with the external LNA disconnected; the script keeps both the HackRF RF amplifier and antenna-port power off. Do not connect a transmitter directly to the HackRF input; its [specified maximum input is −5 dBm](https://hackrf.readthedocs.io/en/stable/hackrf_one.html).

By default, the script asks the Wi-Fi adapter for the **connected 2.4 GHz AP's current frequency**, then tunes the HackRF to it. No channel number needs to be entered. During development, the room AP was on channel 1 (2412 MHz). For another known AP, select its SSID or exact BSSID. Manual frequency selection is still possible when no Wi-Fi adapter is available:

```bash
python3 experiments/wifi_bearing_meter.py
python3 experiments/wifi_bearing_meter.py --ssid MyNetwork
python3 experiments/wifi_bearing_meter.py --bssid F8:1A:67:FF:22:D8
python3 experiments/wifi_bearing_meter.py --freq-mhz 2437
```

For the walking game, start the local live plot and open the printed URL in a browser on the same computer:

```bash
python3 experiments/wifi_bearing_meter.py --web
# Open http://127.0.0.1:8765/
```

The browser shows a cold/cool/warm/hot score and a rolling 60-second graph. A **gap / No clear burst** means this receiver did not resolve a channel burst in the latest window; it does **not** prove the router is absent. It is served only on localhost. Add `--csv walk.csv` to keep a longer record; new CSV files include raw dBFS values and the 0–100 heat score (blank when no burst was resolved). Stop the meter with Ctrl-C.

The lookup runs at startup; restart the meter if the AP changes channel during a long run. Use a new CSV file and repeat the angular scan if the frequency changes between angles; the script rejects mixed frequencies or gain settings in one CSV file. The adapter's BSSID lookup selects a *frequency* only. HackRF channel power still includes other APs and devices on that frequency, so it does not prove that the measured peak belongs to the selected AP. If the source identity is unknown or the source hops rapidly across frequencies, a frequency scan alone cannot provide a reliable target-specific bearing; the receiver must first recognize the source's transmissions.

### What the numbers mean

The script divides the I/Q stream into **100-microsecond windows** (2,000 complex samples each). For every window it averages the squared I and Q values after removing the receiver's DC offset, then converts power to a relative dBFS value. The default rolling measurement window is **1 second**, or about 10,000 short windows:

- `floor` is the median window power (the middle value). It is the local background, including receiver noise and any continuous RF energy, **not** a calibrated noise figure.
- `burst` is the 99.9th percentile window power (around the tenth strongest short window out of 10,000). It favors short transmissions over quiet time but may be from any device on that channel.
- `above floor` is `burst − floor` in dB. Below **3 dB above floor**, the meter shows **No clear burst** and a graph gap because it cannot separate a transmission from the background. This threshold is a display heuristic, not Wi-Fi packet decoding. At 3 dB it maps to heat 0; at **20 dB** it maps to 100. Cold/cool/warm/hot are display labels, not distance estimates. Change the scale with `--cold-db` and `--hot-db`; keep it fixed while comparing positions.

The display and plot refresh every **0.1 seconds**, using the latest 1 second of RF samples. A new strong burst can appear on the next update; an old burst may remain for up to 1 second. Hold the antenna still for **3–5 seconds** at each position to judge a trend because Wi-Fi traffic is intermittent. Use `--window-seconds 2` for a steadier but slower display, or `--window-seconds 0.3` for a faster but jumpier one.

Wi-Fi is packet based: the AP and phone take turns on the **same channel** when the phone is associated with that AP radio, with silence between frames. APs commonly send short beacons about every 100 ms, and application data arrives in bursts. [Cisco's RF guide](https://www.cisco.com/c/en/us/td/docs/wireless/controller/9800/technical-reference/wireless-rf-reference-guide.html) describes the shared half-duplex channel, and [its AP guide](https://www.cisco.com/c/en/us/td/docs/wireless/access_point/csbap/wap581/Admin_Guide_en_us/b_WAP581_Admin_Guide_New/m_wireless.html) documents the common beacon interval. The meter's automatic frequency lookup is for the **computer's** Wi-Fi connection; a phone on the same SSID may have joined the router's **5 GHz** radio instead. Check the phone's band/channel in its Wi-Fi details or in the router's client list before comparing it with the 2.4 GHz HackRF reading. A power-only HackRF reading cannot determine whether a missing burst means **idle airtime** or **the target fell below reception level**. For a router-specific bearing, use `ap_beacons.py`, which picks out each AP's beacons by their timing, or attach the Yagi to a Wi-Fi receiver that can measure per-frame signal level and filter frames by the router's BSSID.

The default IF/baseband gains are now **24/24 dB** because they made bursts more visible in the room test. If `CLIPPING` appears near the router, reduce `--lna` or `--vga`, then keep those gains fixed for the entire walk. Higher gain alone does not make a weak signal distinguishable from noise. [HackRF's receive-gain guide](https://hackrf.readthedocs.io/en/latest/setting_gain.html) recommends starting with its RF amplifier off and moderate IF/baseband gain. Check that the Yagi connector and adapter have mating center pins: HackRF uses SMA, and an RP-SMA antenna can seem attached while [making no RF contact](https://hackrf.readthedocs.io/en/latest/hackrf_connectors.html).

For a reproducible angle test, mark the Yagi's direction in degrees, hold it still for at least 5 seconds at each angle, and compare the printed **median detected burst for this run**. You can log the individual readings:

```bash
python3 experiments/wifi_bearing_meter.py --angle-deg 0  --seconds 5 --csv ap_scan.csv
python3 experiments/wifi_bearing_meter.py --angle-deg 15 --seconds 5 --csv ap_scan.csv
python3 experiments/wifi_bearing_meter.py --angle-deg 30 --seconds 5 --csv ap_scan.csv
```

Scan across the full circle, then repeat in reverse order. A plausible bearing is a repeatable dominant peak near the known AP direction, preferably confirmed at another location. Indoor reflections and Yagi side lobes can produce other peaks; changing Wi-Fi traffic can change the level at a fixed angle. If multiple APs share the channel, this meter cannot tell which one produced the peak; use `ap_beacons.py` for a per-AP level.

## Research

[Prior art and next decisions](docs/research.md) consolidates off-the-shelf products, DIY designs, source links, limitations and the proposed test sequence.
