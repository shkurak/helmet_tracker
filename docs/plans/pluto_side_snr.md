# Antenna SNR computed on the Pluto

Written 26 November 2026 in the field, during the helmet scan test (`docs/field_tests/2026-11-26_helmet_scan_checklist.md`).
Idea only, nothing built. Do it only if the faster Pi-side reads (below) turn out too slow on the OSD.

## Why

The helmet lock reads one antenna at a time through the RF switches (az0 = right, az1 = left, el), on RX1 only
(RX2 dead since 22 Nov). The bearing compares L and R, so two things matter:

- **How often each antenna is read**: the OSD row 2 (`L nn   R nn`) and the bearing update with every reading.
- **How far apart L and R are read**: the signal really changes between reads. In the 10:58 log, with the helmet still
  (11:52:18–38), the same antenna changed by a median of 1.5–3 dB and 10 % of the time by more than 4–8 dB between
  reads ~0.7 s apart, while one 12 ms read is accurate to ~0.3 dB. So part of the dDB jitter is fading between the L and the R read, not noise.

| Pi-side reads | One read | Analysis (Pi, numpy) | Each of L / R |
|---|---|---|---|
| iio_readdev process, 12 ms, 4 channels (before 26 Nov 13:00) | 0.19–0.28 s | ~0.09 s | ~0.7 s |
| Open libiio buffer, 6 ms, RX1 only (`--lock-ms 6`, 26 Nov) | 0.030 s | 0.037 s | ~0.2 s expected, to be measured |

**Why not stream continuously to the Pi** (SDR++ shows a gapless waterfall, but a waterfall hides dropped blocks):

- **USB:** one channel at 20 MS/s is 80 MB/s, but this Pi gets ~28 MB/s from the Pluto, so ~7 MS/s at most. The FPV
  measurement needs the 20 MHz: the band power is 0.3–5 MHz from the carrier and the noise reference is 7.5–9.5 MHz.
- **CPU:** the Pi Zero needs 37 ms of numpy for 6 ms of samples, about 6 times slower than real time.

On the Pluto the samples go from the AD9363 straight to its own memory over DMA, at full rate, with no USB in between.

## The board

PlutoSky R2 (see the memory and `docs/findings/plutosky_chain.md`): AD9363, **Zynq 7020** (2× Cortex-A9 ~667 MHz
with NEON, a large FPGA), ADI firmware v0.38 on the internal flash (Tezuka firmware from an SD card is the other
option), GbE, ssh `root@192.168.2.1` (password `analog`) over the USB network port. The root filesystem is in RAM: anything
copied there is gone after a reboot. There is no Python on the stock firmware.

## Design

1. **A C program on the Pluto** (`pluto_snr`), cross-compiled on the laptop (arm-linux-gnueabihf, libiio from the
   firmware's sysroot), using the local libiio context (`local:`). It sets the frequency and the manual gain, keeps one
   RX1 buffer open, and for each antenna slot:
   - drops a guard of samples after the switch (switch settling and DMA latency, to be measured),
   - takes ~1–2 ms, computes the same numbers as `df_live.band_detail` (band power 0.3–5 MHz, noise 7.5–9.5 MHz,
     peak of full scale), with a 256-point FFT and NEON (ARM Ne10 or a plain radix-2 in C),
   - sends one small UDP packet to the Pi: time, antenna, band power, noise, SNR, peak.
2. **The Pi** (head_app scan lock) starts it over ssh when a lock starts (frequency and gain as arguments) and stops it when the lock ends
   (the sweep keeps using iio_readdev, which cannot share the Pluto with an open buffer). The Pi reads the UDP
   packets instead of capturing. Bearing, elevation, OSD and log as now.
3. **Boot:** `helmet_scan.sh` copies the binary to the Pluto at every start (the Pluto forgets it at a reboot).

Paper estimate (not tested): a 2 ms read ≈ 40 000 samples ≈ 156 FFTs of 256 points ≈ 1.6 Mflop, ~3–5 ms on one A9 core
with NEON. **~200 readings a second, ~70 per second for each of L and R**, with L and R a few ms apart instead of
~0.07–0.3 s. A fully continuous version (every sample used) would need the band powers computed in the FPGA: an HDL
change to the ADI Pluto design, weeks of work, not planned.

## Antenna switching: the open question

At millisecond slots the Pluto must know which samples came after which switch. Two ways:

- **The Pluto drives the switches** (best: the switch time and the samples are on one clock). The AD9363 has the spare
  outputs GPO0–3 (set through the ad9361-phy attributes / registers), and the Zynq has GPIOs, but **it is not known
  whether the PlutoSky R2 brings any of them out to a header**. Check the board and its schematic, and the pins' logic
  level (the Pi drives the HMC849A CTRL inputs with 3.3 V today). Two lines are needed (SW1 GPIO17, SW2 GPIO24 today).
- **The Pi keeps switching** and tells the Pluto by UDP. The USB-network latency jitters (ms), so each slot needs a longer
  guard, or the program detects the switch from the level step. Simpler to wire, slower and less exact.

## Steps (when it is wanted)

1. Board: find spare GPO / GPIO pins on the PlutoSky R2 header; meter them while toggling from the Pluto shell.
2. Toolchain: cross-compile a hello-world with libiio for the v0.38 firmware; run it from `/tmp` on the Pluto.
3. Capture timing on the Pluto: open RX1 buffer, refill time for 1, 2, 6 ms; CPU for the FFT band powers.
4. Compare with the Pi: same source, same antenna, the Pluto's SNR against `band_detail` on the Pi (within ~0.3 dB).
5. Switch timing: toggle the switch from the Pluto, find the guard (how many samples after the toggle still show the old
   antenna) with a strong FPV source on one antenna only.
6. head_app: `--pluto-snr` lock mode reading the UDP packets; log as now (cap detail per reading).
7. Field: L / R rate, dDB jitter with the helmet still against the Pi-side reads (the 10:58 log numbers above).

## Cheaper steps first

1. **Overlap on the Pi:** fetch the next antenna's buffer while numpy analyses the previous one (thread):
   ~0.04 s per read instead of ~0.07, about 0.1 s for each of L and R. A small change.
2. **AD9363 hardware RSSI** (`in_voltage0_rssi`): a tiny attribute read, no samples, so maybe 50–100 reads a second
   from the Pi with nothing new on the Pluto. But it is the power of the whole 20 MHz, not the band SNR, so test first
   whether it follows the drone as well (same source, RSSI next to band SNR, on and off the beam).
3. **This plan**, if tens of readings a second, or L and R a few ms apart, are needed.
