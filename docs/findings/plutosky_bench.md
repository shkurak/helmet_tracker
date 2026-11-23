# PlutoSky R2: first bring-up and replay test

Date: 2026-10-13, about 21:40–23:15. Indoors, on a table. The Mavic was no longer available, so the HackRF replayed this
afternoon's recording of its video link (see docs/findings/mavic_link.md) as the test source.

## Summary

- The PlutoSky R2 works. It runs ADI firmware v0.38 from internal flash, already covers **70–6000 MHz**, and is
  already in **2r2t** (two-channel) mode. No unlock was needed.
- The HackRF replay of the Mavic link (at 2472 MHz, 1 m away, into a 2.4 GHz Yagi on RX1) was received **with its
  fingerprint intact**: 42.7% duty, 10 ms autocorrelation 0.79, and 20 ms autocorrelation 0.71. The original recording gives
  41.5% / 0.59 / 0.75 with the same method.
- The 5.8 GHz attempt failed. **The HackRF's "trimmed 5.8 GHz" antenna radiates about 50 dB worse at 5.8 GHz than at
  2.4 GHz.** The Pluto's 5.8 GHz receive chain itself was fine.
- With nobody moving, the received level is stable to about 0.6 dB (p10–p90). The only changes were steps of 1–2 dB when
  something in the room moved, plus short Wi-Fi spikes. Temperature had no visible effect.

## Bring-up

| Item | Finding |
|---|---|
| Boot switches | The switch body reads "ON" / "KE". "KE" is probably the switch maker's mark. sw1 ON + sw2 off = QSPI flash (factory, ADI firmware). Both ON = SD card (Tezuka). Both off = JTAG. Change them only with the power off. |
| USB-C "DEBUG" port | Carries only the FTDI FT2232 (JTAG plus serial console on `/dev/ttyUSB1`, 115200 baud, login root/analog). **There is no network link on it.** |
| Other USB-C port | The PlutoSDR USB gadget (`0456:b673`). It appears as a network card: the laptop gets 192.168.2.10, the board is **192.168.2.1**. Ethernet (eth0) is 192.168.1.10. |
| Model | `Analog Devices PlutoSDR Rev.C (Z7020-AD9361)`, fw v0.38, serial 104473023196000bf5ff1a00aae12c3ca8 |
| Firmware env | `mode=2r2t`, `maxcpus=1`. The LO range is already 70 MHz–6 GHz. |
| Linux libraries | `libiio0 libad9361-0 libiio-utils` (Ubuntu 22.04: libiio 0.23). The SDR++ PlutoSDR plugin needs the first two. |
| Throughput | Two channels via `iio_readdev` reach about 21 MB/s (USB 2.0), roughly 2.5 MS/s per channel streamed. For gap-free bursts at 20 MS/s, capture single DMA buffers. |
| Idle noise, 5.8 GHz, gain 50 | RX1 −45.8 dBFS, RX2 −46.2 dBFS. The channels match within 0.4 dB. |
| SDR++ | The PlutoSDR source has no channel selector and always streams **RX1**. Run only one Pluto client at a time. |

**The Pluto rebooted three times while cables were being swapped.** This was not caused by the HackRF: the Pluto
stayed up through 30 s of HackRF transmitting. After a reboot it comes back at LO 2400 MHz, 30.72 MS/s and
**slow_attack AGC at 71 dB**. That made several measurements wrong until it was noticed. The tools now re-apply all settings
before every capture, and `pluto_live.py` re-applies them when the LO no longer matches.

## 5.8 GHz carrier test: why it failed

HackRF CW at 5821 MHz, amp off, 1 m. Pluto at 5819.5 MHz, 20 MS/s, gain 50. Level is in a 2.4 kHz FFT bin over the noise.

| Change | RX1 carrier |
|---|---|
| Patch → filter → limiter → RX1, HackRF TX gain 47 | +12.9 dB |
| Patch rotated 90° (it is **linear vertical**, not circular) | **+24 dB** (+11 dB gained) |
| Limiter removed, settings re-applied | +18 dB, the same as the stock antenna on RX2 (+19 dB) |

A level of +60 dB or more was expected. As a cross-check at **2.4 GHz**, HackRF TX gain **0** with Pluto gain 30 came out **11 dB
stronger** on RX2 than 5.8 GHz at TX gain 47. That is about 58 dB in favour of 2.4 GHz. Only about 8 dB of it is path loss,
and a few dB is the HackRF's weaker output at 5.8 GHz. The HackRF's port and transmitter are fine, so **the trimmed antenna
is the problem at 5.8 GHz**. It behaves like a 2.4 GHz antenna.

- The limiters made no measurable difference.
- The patch is a Hawksworth "Cyclops 5.8G": 5700–5950 MHz, a claimed 14 dBi (probably optimistic), linear vertical, SMA. It radiates
  from the flat front face. **Polarisation must match**, or it costs 10–20 dB or more.

## Replay test at 2472 MHz

- Setup: RX1 = 2.4 GHz Yagi → 2.4 GHz filter → limiter. RX2 = 5.8 GHz filter → patch (not used). HackRF on the
  other side of the table, 1 m away, with its trimmed antenna.
- Replay file: the 5 s Mavic recording scaled ×6 (rms 3 → 19 of 127, 0.01% clipped), looped with
  `hackrf_transfer -t … -f 2472000000 -s 20000000 -b 20000000 -a 0 -x 30 -R`. The scaled file was not kept; make it again with
  `np.clip(cs8 * 6, -127, 127)`.
- Wi-Fi occupancy survey (RX1, burst duty with the HackRF off): 2412 10.1%, 2427 7.4% (plus a clipping-level signal),
  2442 8.2%, 2457 1.3%, **2472 0.4%**.

| HackRF TX gain | Total (dBFS, gain 40) | Burst/gap p90 | Duty | ac 10 ms | ac 20 ms |
|---|---|---|---|---|---|
| off | −46.1 | +7.7 | 14% (Wi-Fi) | 0.20 | 0.26 |
| 0 | −40.9 | +7.6 | 16% | 0.07 | 0.02 |
| 10 | −43.7 | +6.0 | 46% | 0.58 | 0.55 |
| 20 | −38.3 | +8.4 | 46% | 0.64 | 0.55 |
| 30 | −29.7 | +9.0 | 43% | 0.79 | 0.71 |

- The replay shows less burst contrast than the original (+9 vs +12.7 dB). It re-transmits the recorded HackRF noise between
  bursts, and the recording's DC spike goes out as a carrier at the centre.
- The recording itself is steady: across 50 blocks of 100 ms, the burst level is +11.5 to +12.8 dB over the floor, the duty is 39–46%,
  and the floor varies by 0.1 dB (`captures/rf_scans/20261013_mavic_recording_level_vs_time.png`).

## Level stability (TX gain 30, Pluto gain 40, nobody moving)

- **60 s:** median −29.5 dBFS, p10–p90 −30.1 to −29.5. There were four one-second spikes of +3 to +4.5 dB that left duty and frame
  score unchanged, which looks like Wi-Fi on top (`logs/pluto_replay2472_still60s.log`).
- **10 min:** flat at −29.5, then a **step of −1.3 dB within 10 s at 23:07:50**, then flat at −30.8. Burst/gap, duty and
  frame score didn't change. Over the same time the AD9361 rose smoothly from 37.7 to 39.5 °C and the Zynq from 52.0 to 53.6 °C,
  with no jump. So the step was a change in the room or path, not drift in the equipment (`logs/pluto_replay2472_10min*.log`).
- The level changes over minutes that showed in SDR++ are this effect: indoor multipath at 1 m. SDR++'s FFT
  on a 40%-duty signal also flickers.
- For bearing: take the median over a few seconds per angle, step through the angles quickly, and come back to a reference
  angle now and then. Outdoors these steps should be much smaller.

## Next

- Get a working 5.8 GHz antenna for the HackRF, check the trimmed one, then repeat the replay at 5819.5 MHz into the patch.
- Use `pluto_live.py` to measure the Yagi's response (front/side/back) at 2472 MHz.
- When the second patch and the attenuators arrive, run the conducted calibration and two-channel tests in docs/hardware/plutosky_setup.md.

## Tools

```
python3 legacy/early_rf_2026-10/pluto_live.py --fc 2472 --gain 40 --rx 1        # live level, burst duty and 10/20 ms frame score, ~1 line/s
python3 legacy/early_rf_2026-10/pluto_check.py --rx 1 --fc 2472 --gain 30 --base base2472.npy   # one capture vs a baseline (first run saves it)
iio_attr -u ip:192.168.2.1 -c ad9361-phy temp0 input    # AD9361 temperature (m°C)
```
