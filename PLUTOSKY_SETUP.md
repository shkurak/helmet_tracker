# PlutoSky R2 two-channel bearing setup

Planned wiring for the OpenSourceSDRLab PlutoSky R2 (AD9363), as of 12 October 2026. The board has not arrived yet. The signal levels below are estimates from datasheet and listing figures and must be checked on the bench.

Two identical 5.8 GHz patches point left and right of straight ahead. The board receives both channels at the same instant, so the left/right cue comes from the RX1−RX2 level difference (amplitude comparison). The phase difference is a later refinement.

## Notation

```
->      plugs straight into the next socket
-       SMA male–male adapter
=A=>    SMA male–male cable "A"; cables A–E are one length from one batch
[20]    20 dB, 2 W SMA attenuator (male in, female out)
```

Assumed connectors: the patches have SMA plugs, and the LNAs, filters, limiters, splitter and board have SMA sockets. Check each part on arrival: an RP-SMA part seems to fit but makes no contact.

## 1. Bearing setup (normal use)

```
[Patch L]->[LNA1]-[BPF1]-[LIM1]=A=>[RX1] \
                                          PlutoSky R2 ==USB-C or Ethernet==> laptop
[Patch R]->[LNA2]-[BPF2]-[LIM2]=B=>[RX2] /  (TX1, TX2 disabled)
```

- Power LNA1 and LNA2 from one supply through a Y-cable, so their gains drift together.
- The LNA stays first, at the antenna. Filter loss (≤2 dB) and limiter loss (≤3 dB) after it cost only tenths of a dB of sensitivity.
- Mount the PlutoSky on the same plate as the antennas, so cables A and B stay short (15–30 cm). Only power and USB/Ethernet run to the laptop.
- Use fixed, equal receive gain on both channels (manual gain, no AGC).

Top view, looking down:

```
   ↖ beam L (−30°)          ↑ 0°          beam R (+30°) ↗

            ╱ Patch L                  Patch R ╲
           ╱                                    ╲
```

- Both faces turn outward. Try 20°, 30° and 40°.
- Mount both patches with the same polarisation orientation (both vertical), tilted up 10–15°.
- Screw the LNA/filter/limiter stacks to the plate; don't let them hang off the patch connectors.

## 2. Conducted calibration with the PlutoSky's own TX1

This measures the gain and phase difference between the two receive chains, from the LNA input to the RX port. Unplug both patches:

```
                                 +=C=>[LNA1]-[BPF1]-[LIM1]=A=>[RX1]
[TX1]->[20]->[20]=E=>[splitter]--+
                                 +=D=>[LNA2]-[BPF2]-[LIM2]=B=>[RX2]
```

TX1, RX1 and RX2 are all on the PlutoSky. Estimated levels with TX1 set to −20 dB in software, assuming the AD9361 family's maximum output of about +7 dBm:

| Point | Level |
| --- | --- |
| TX1 output | ≈ −13 dBm |
| After both attenuators (40 dB) | ≈ −53 dBm |
| Each LNA input (resistive splitter, −6 dB) | ≈ −59 dBm |
| After the LNA (+20 dB) | ≈ −39 dBm |
| RX input (after filter and limiter) | ≈ −44 dBm |

Even with TX1 at full power (0 dB attenuation in software), the RX input stays around −24 dBm. That is far below the board's +2.5 dBm maximum, and the limiter (0 dBm threshold) stays idle.

1. Transmit a tone 100 kHz–1 MHz away from the receive centre frequency, not on it.
2. Measure the RX1−RX2 gain and phase difference.
3. Swap the cable ends at the LNA inputs (C to LNA2, D to LNA1) and measure again. The average of the two cancels the splitter and cable C/D differences.
4. Leakage check: unplug cable E at the splitter. What RX1 and RX2 still show is TX1 leaking inside the board. It should be at least 40 dB below the level in step 2.

Repeat after reboots and retunes until it is clear whether the phase difference stays the same.

## 3. Over-the-air calibration and pattern

```
[HackRF TX]->[12 mm strip antenna]  ~~ 5–10 m, outdoors ~~>  [both patches in setup 1, on the tripod]
```

- First put the source straight ahead (0°). The RX1−RX2 difference there is the whole-system mismatch, patches included. Subtract the electronics part from section 2 and store the remainder as the antenna mismatch. After that, only the conducted calibration needs repeating.
- Then turn the tripod in 10° steps to record the left/right response curve.
- Keep the HackRF TX amp off and its TX gain low. At most it gives 0 dBm at 5.8 GHz, about −50 dBm at the patches at 5 m.
- 5 m is well beyond the roughly 1 m this array needs for a stable pattern.
- The HackRF and PlutoSky clocks differ by a few ppm, so the tone can appear up to tens of kHz away from where it was set.

## 4. Noise and crosstalk checks

A 20 dB attenuator with its far end left open works as a 50 Ω load.

```
a) board alone:   [20]->[RX1]                          (then RX2)
b) whole chain:   [20]->[LNA1]-[BPF1]-[LIM1]=A=>[RX1]  (then channel 2)
c) both loaded:   chain b on channel 1 and channel 2 at the same time
```

- b − a: a noise rise of 10 dB or more means the 20 dB LNA is enough. About 5 dB means the board is too deaf at 5.8 GHz.
- c: RX1 and RX2 should be unrelated noise. A signal that appears in both at once comes from the board itself and would bias weak-signal bearings.

## Parts for this setup

| Part | Qty | Status |
| --- | --- | --- |
| PlutoSky R2 AD9363 | 1 | ordered |
| Cyclops 5.8 GHz patch | 2 | on hand or ordered |
| WYDZ 20 dB LNA | 2 | on hand or ordered |
| 5.8 GHz band-pass filter | 2 | on hand or ordered |
| PIN limiter, 0 dBm | 2 | on hand or ordered |
| SMA male–male adapter | 4 | on hand; all four used in setup 1 |
| SMA male–male cable, 15–30 cm, one batch (A–E) | 5 | to order |
| 20 dB, 2 W SMA attenuator | 2 | to order |
| 1:2 splitter rated to 6 GHz | 1 | to order |
| Spare SMA male–male adapters / female–female barrels | 4 / 2 | to order |
| microSD card, 16–32 GB | 1 | to order |
| USB-C data cable | 1 | check the box first |
| LNA power supply with Y-cable | 1 | check |
| Mounting plate, tripod with degree scale | 1 | make |
| HackRF and 12 mm strip antenna | 1 | on hand |
