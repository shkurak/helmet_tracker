# Future work: phase-coherent ESP32-C5 receivers at 5.8 GHz

A separate track from the Pluto bearing prototype (docs/plans/prototype_plan.md) and the turntable (docs/hardware/turntable_parts.md). Idea
from 20 October 2026: build an ESPARGOS-style coherent array from ESP32-C5 chips. The C5 is the only ESP32 that tunes
to 5 GHz (4.8–6.0 GHz with the open esp-sdr firmware), so it could receive the Mavic link at 5819.5 MHz.

Order: **1. resolder the crystal on a ready-made board by hand → 2. custom PCB with one shared clock.**
Step 1 only proves the method on the C5; step 2 is the real array.

## Background

- **esp-sdr** (https://espargos.net/espsdr/, https://github.com/ESPARGOS/esp-sdr, GPL-3.0): raw I/Q from the modem's
  debug sample dump. On the C5: 4–80 MS/s, 10-bit I/Q, snapshots up to 16 380 samples with gaps, analog bandwidth
  ~13–54 MHz, gain not calibrated in dB, USB Serial/JTAG. No shared trigger between chips in the open firmware.
- **How ESPARGOS stays coherent** ([arXiv 2502.09405](https://arxiv.org/abs/2502.09405),
  [2408.16377](https://arxiv.org/abs/2408.16377), docs `combined-arrays`, `iq-sampling`):
  1. One shared reference clock (40 MHz on their chips) for every ESP32, so all LOs and sample clocks are locked.
  2. A phase reference: an RF switch in front of every receiver chooses antenna or a common reference signal fed
     through a resistive divider and equal microstrip lines. Calibration: h_cal = h_ota / h_ref · e^(−jφ_path).
  3. The synthesizer phase is random after every reset and retune, so calibration is repeated each time.
  4. Clock and reference share one coax (split by low-pass / high-pass filters); boards join through a resistive
     splitter with equal cables; ~1 Vpp at each SYNC IN, no more than 3.3 Vpp.
  ESPARGOS One is 2.4 GHz only, built on ESP32-C61, firmware closed. Nobody published a 5 GHz C5 version (as of Oct 2026).
- **C5 specifics**:
  - The C5 firmware supports **only a 48 MHz crystal** (±10 ppm). A 24 nH series inductor sits on XTAL_P.
  - Espressif doesn't document an external clock into XTAL_P for the C5. Untested: plan for a sacrificial board.
  - The Pluto already does all of this (AD9363: 2 coherent RX). The C5 array is a cheap, scalable alternative,
    not a replacement for the current prototype.

## Step 1: hand rework of a ready-made board

Board: **Seeed XIAO ESP32-C5** (bare QFN48 chip, U.FL only, 8 MB flash + 8 MB PSRAM; about 470 ₴ on AliExpress,
item 1005011942553708). Design files: [schematic](https://files.seeedstudio.com/wiki/XIAO_ESP32C5/res/Seeed_Studio_XIAO_ESP32C5.pdf),
[KiCad](https://files.seeedstudio.com/wiki/XIAO_ESP32C5/res/Seeed_Studio_XIAO_ESP32C5.zip).

Where things are (photo with USB-C up): everything is **under the metal shield can** (white FCC label; the can is not
in the KiCad files). X1 (48 MHz, 1.6×1.2 mm) sits under the can's right edge, BOOT-button side, about halfway up.
L4 (24 nH, XTAL_P to the chip) and C14 (load cap, XTAL_P) are just above it; C15 (load cap, XTAL_N) just below.
The Waveshare C5-Zero also has a can; module boards (DevKitC-1/1U, WeAct, Olimex MOD) hide the crystal inside the module.

Plan:
1. Buy 3 XIAOs: one for the turntable (never reworked), two for the experiment (one may die).
2. Buy a 48 MHz TCXO (±0.5 ppm, clipped sine or CMOS), a 2-way resistive splitter, thin coax (1.13 mm U.FL pigtails).
3. Board A alone:
   - Hot-air the can off.
   - Remove X1, C14, C15.
   - Feed the TCXO through ~10–100 pF onto the XTAL_P pad (crystal side of L4), coax shield to the nearest ground.
     Leave XTAL_N open.
   - Check: boots? USB works? esp-sdr locks at 5.8 GHz? The HackRF tone appears at the right offset, and how far off
     in ppm, compared with the Pluto?
4. Board B the same way. Both from one TCXO through the splitter, equal cables.
5. Coherence test: HackRF CW → 2-way splitter → both U.FL inputs, both at 5819 MHz.
   - Is the phase difference between the boards stable over minutes?
   - What happens after a retune or reset (expect a new random offset)?
   - Capture alignment: with no shared trigger, a 1 µs offset at a 400 kHz tone offset = 144°. Find the offset by
     cross-correlation on a wideband signal, or add a GPIO trigger to the firmware.
6. Can: refit with a notch for the coax, or leave off and measure the direct pickup (antenna terminated, source on).

Done when: two boards hold a stable phase difference (spread of a few degrees) for minutes on a split CW tone.
Stop if: the C5 doesn't run from an external clock, or the rework keeps killing boards. Go to step 2 directly.

## Step 2: custom PCB with one shared clock

- 2–4 bare ESP32-C5 chips (ESP32-C5HF4 or HR8 at LCSC/JLCPCB) on one board, each with its own flash/PSRAM as needed,
  RF match and U.FL or SMA.
- One 48 MHz TCXO → clock fan-out buffer or resistive divider → equal-length lines to every XTAL_P.
- Phase reference: an SPDT RF switch at 5–6 GHz in front of every receiver (antenna / reference), the reference fed
  through a resistive divider and equal microstrip lines. Reference source: a HackRF tone first; later the board's own
  C5 transmitter (ESPARGOS master idea).
- Clock + reference on one coax (LPF/HPF split) so boards can be chained into bigger arrays.
- Shield can over each chip; equal RF lines; 4-layer board.
- Starting points: Espressif's C5 hardware design guide and schematic checklist (48 MHz crystal, 24 nH on XTAL_P,
  RF matching values, 50 Ω lines); Espressif KiCad library; ESPARGOS hardware paper for the reference network.
- Firmware: esp-sdr plus a shared trigger (one GPIO line to all chips) and a host script that merges captures and
  applies the calibration. Then compare against the Pluto on the same source.

## Open questions

- Does the C5 accept an external 48 MHz clock on XTAL_P at all, at what level? Ask Espressif or the ESPARGOS authors.
- Does esp-sdr capture at 5.8 GHz reliably on the C5 (gain table, LO lock, spurs)? Test on one stock XIAO first.
- Which 5–6 GHz SPDT switch has enough isolation (≥30 dB) and is easy to solder?
- Is a single C5 with a spinning patch on the turntable (no sync needed) enough for direction finding before any of this?
