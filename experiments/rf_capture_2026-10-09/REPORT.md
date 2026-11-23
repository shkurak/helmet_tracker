# HackRF receive check — 2026-10-09

> **Superseded.** The 5.8 GHz conclusions below came from an unsuitable 110–117 mm whip. On 2026-10-10 a trimmed 5.8 GHz strip antenna received the same-room 5745 MHz hotspot's beacons ~12 dB above the noise floor, and ~16–18 dB at 2 m with the external LNA ([docs/findings/antenna_5g8.md](../../docs/findings/antenna_5g8.md)). The 5.8 GHz receive path works. The raw `.iq` captures named below were deleted on 2026-10-11; the sweep CSVs and plots remain.

Setup: HackRF One with the user's **110 mm minimum-length telescopic whip** connected to RX. All HackRF captures were **receive only**, with RF amplifier and antenna-port power off. The antenna is not calibrated for 5.8 GHz. The local Wi-Fi adapter was used separately to identify access points.

![Summary of four spectrum sweeps](spectrum_summary.png)

## Device check

`hackrf_info` detected HackRF One, serial ending `2d8d45a7`, firmware `n_250816` (API 1.08). All four spectrum sweeps and four I/Q captures started, streamed and closed normally. A planned timeout ended each sweep with SIGINT; the shell's exit code 124 is expected for those runs, not a HackRF error.

The 2412 MHz I/Q capture is a positive RF control: in 30,000 non-overlapping 100 µs windows, the median power was −46.23 dBFS, the 99th percentile −6.50 dBFS, and **13.4%** of windows exceeded the median by 3 dB. This is clear over-the-air burst activity on a channel where the Wi-Fi adapter also saw a strong access point. It shows the USB stream and at least the 2.4 GHz receive path work. It does **not** prove full 5.8 GHz sensitivity or rule out a partially damaged front end.

## Spectrum results

| Scan | Settings | Result |
| --- | --- | --- |
| [Mavic 5.8 GHz band](58_sweep.csv) | 5725–5850 MHz, 20 s, IF/VGA 16/16 dB, 1 MHz bins | 1,161 complete sweeps. Median bin levels were very flat (median of per-bin medians ≈ −69.2 in HackRF sweep's relative units); no obvious occupied channel stood out. This is a local baseline only. |
| [Known local 5 GHz Wi-Fi band](5g_low_sweep.csv) | 5150–5250 MHz, 15 s, same gain | A feature appeared around 5183–5187 MHz, near an AP reported on 5180 MHz. Follow-up fixed-frequency recordings at 5180 MHz (`5180_control.iq`), 5220 MHz (`5220_control.iq`), and 5180 MHz at higher gain (`5180_gain24.iq`) found a narrow persistent feature but no clear bursty 20 MHz Wi-Fi signal. **Do not identify this feature as that Wi-Fi AP from RF power alone.** |
| [Low edge of 6 GHz Wi-Fi](6g_low_sweep.csv) | 5925–5980 MHz, 15 s, same gain | No obvious occupied channel in this limited slice. The whip is unsuitable for ruling out weak signals. HackRF One is specified only through 6 GHz, so this is not a scan of the full 6 GHz Wi-Fi band. |
| [2.4 GHz positive control](24_control_sweep.csv) | 2400–2485 MHz, 10 s, same gain | Activity around known local Wi-Fi channels; confirmed by 2412 MHz I/Q (`2412_control.iq`) at 24/24 dB gain. |

Sweep CSV values are **relative**, not calibrated dBm. A sweep samples each frequency intermittently and can miss sparse transmissions. The Mavic's power/link state was not logged for these captures.

## Wi-Fi adapter scan

The adapter (`wlp42s0`) reported one 5 GHz access point, **Brat_5G**, on channel 36 / **5180 MHz**, signal score 17/100. It reported no 5.8 GHz access point. Its `iw phy` capabilities list only 2.4 and 5 GHz bands, **no 6 GHz frequencies**, so it cannot discover 6 GHz Wi-Fi networks. This is a capability limit, not proof that none are nearby.

## Follow-up: complete 2.4 GHz channel check

A refreshed adapter scan found these 2.4 GHz access points. The adapter's signal scores are relative and can change from scan to scan:

| Channel / center | Networks detected by Wi-Fi adapter |
| --- | --- |
| 1 / 2412 MHz | Brat_2, Mikro Tik |
| 2 / 2417 MHz | Zozulia |
| 4 / 2427 MHz | TP-Link_7394, one hidden SSID |
| 6 / 2437 MHz | ARTEM |
| 7 / 2442 MHz | St1ff 2.4, one hidden SSID |
| 11 / 2462 MHz | Shevchuk, Solum_2, Solum_2_IoT, Xiaomi_20B4 |

The longer [repeat sweep](24_repeat_sweep.csv) made 1,625 passes across 2400–2485 MHz without stream errors. Fixed-frequency, 2-second HackRF I/Q captures at 2412 MHz (`2412_control_gain16.iq`), 2437 MHz (`2437_control_gain16.iq`), and 2462 MHz (`2462_control_gain16.iq`) used identical RF/IF/baseband gains of 0/16/16 dB. In 100 µs windows, the 99th-percentile power exceeded the median by **14.8 dB**, **25.1 dB**, and **7.3 dB**, respectively. Spectral energy rose on **both sides** of each channel center, consistent with wideband Wi-Fi traffic. This is strong evidence that the HackRF's 2.4 GHz receiving path works across the occupied part of the band. The HackRF captures are power measurements; multiple access points on overlapping channels cannot be identified individually from them.

## Follow-up: Brat_5G at 5180 MHz

The refreshed Wi-Fi scan still found Brat_5G on channel 36 / 5180 MHz, now at a weak signal score of **14/100**. A higher-gain HackRF capture (`5180_high_gain.iq`) did not clip, but its bursts were confined mainly to a few narrow slices, while the lower half of the channel stayed near its noise level. This is **not a clear 20 MHz Wi-Fi waveform**. Retuning the HackRF to 5178 (`5178_spur_check.iq`) and 5188 MHz (`5188_spur_check.iq`) did not establish a stable, broad 5180 MHz source. We therefore **cannot prove that the HackRF received Brat_5G** with this 11 cm whip. It may be too weak at this location or the whip may be ineffective at 5 GHz; the narrow feature could be another emitter or receiver-generated interference.

A controlled Brat_5G on/off test is unavailable. If the antenna can be changed or the receiver moved close to the access point, repeat the capture and look for wideband energy that follows the router's channel. A separate known 5 GHz source would test HackRF's 5 GHz path, but would not by itself identify Brat_5G.

## Antenna-connected versus antenna-disconnected control

The user safely removed the whip while HackRF was idle. With the **same** gain and tuning, a 2412 MHz capture without the antenna (`2412_no_antenna_gain16.iq`) had a 99th-percentile rise of only **0.61 dB** above median, versus **14.8 dB** with the whip attached. The strong 2.4 GHz bursts therefore entered through the antenna, adding a direct check that this receive path is working.

At 5180 MHz, a high-gain capture without the antenna (`5180_no_antenna_high_gain.iq`) retained essentially the **same narrow 5183–5184 MHz peak** as the antenna-connected capture: its averaged spectral level in the 5183–5184 MHz bin was 69.1 in relative dB units with no antenna versus 68.9 with the antenna. This peak is internal to the receiver/setup or coupled without the antenna; it **cannot** be attributed to Brat_5G. No clear wideband 5180 MHz Wi-Fi burst was established in the antenna-connected captures.

![Antenna-on/off comparison at 2412 and 5180 MHz](antenna_comparison.png)

## Same-room 5.8 GHz Wi-Fi test

The user activated an access point named **connection** in the same room and connected a phone to it. The Wi-Fi adapter repeatedly identified it on **channel 149 / 5745 MHz**, with a strong relative signal score of **72–75/100**. The whip was connected directly to HackRF, with no external 2.4 GHz filter or LNA. This created a known active source *inside* the Mavic 3's 5.725–5.850 GHz range.

The [active-band sweep](58_connection_active_sweep.csv) completed 870 passes in 15 seconds at the same gains as the [earlier 5.8 GHz baseline](58_sweep.csv). In the 5735–5755 MHz region around the access point, the median per-bin level and 99th-percentile level did not increase meaningfully relative to baseline. A continuous 5745 MHz capture (`5745_connection_gain16.iq`) and higher-gain capture (`5745_connection_high_gain.iq`) likewise showed no repeatable, broad channel activity.

The user extended the whip from 110 to about **117 mm**. Matching high-gain captures at 5745 MHz (`5745_connection_117mm.iq`) and 5775 MHz (`5775_connection_117mm.iq`), a possible wider-channel center, again showed no repeatable bursts in the spectral slices away from the HackRF center artifact. Finally, a 10-second recording (`5745_connection_sustained.iq`) made while the user started sustained phone traffic had a 100 µs window median of **−34.57 dBFS** and 99th percentile of **−34.30 dBFS** after DC removal—a rise of only **0.27 dB**. There was one isolated transient, not repeated Wi-Fi-shaped energy. The preceding 10-second recording (`5745_connection_long.iq`) had the same 0.27 dB rise.

**Conclusion:** This 2.4 GHz receive path works, but the same-room test still did **not** demonstrate HackRF reception at 5.8 GHz. The available long telescopic whip may be very inefficient at 5.8 GHz; a weak or damaged high-frequency RF path is also possible. These causes cannot be separated from these measurements. A known good, correctly connected **5.8 GHz antenna** and a controlled 5.8 GHz signal are the next hardware check.

## Practical conclusion

The HackRF is detected and demonstrably receives 2.4 GHz bursts; no USB or streaming fault appeared. The existing 11 cm whip and lack of a known 5.8 GHz transmitter mean this test **cannot certify** the 5.8 GHz RF path or interpret the quiet 5.8 GHz spectrum as absence of a signal. During the flight, record the DJI Fly Transmission band/channel and repeat the 5.8 GHz sweep with the aircraft linked. A purpose-built 5.8 GHz antenna or controlled known 5.8 GHz source is needed for a meaningful negative test.
