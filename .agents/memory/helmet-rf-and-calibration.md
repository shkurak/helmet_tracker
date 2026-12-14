# Helmet RF Front End, PlutoSky R2 & Calibration

## PlutoSky R2 Hardware & Quirks

- **Board:** OpenSourceSDRLab PlutoSky R2 — AD9363 (reports AD9361 Rev.C), Zynq 7020, 70–6000 MHz `mode=2r2t` out of the box, ADI firmware v0.38 on internal flash (boot DIP `sw1 ON / sw2 OFF`; both ON = SD Tezuka). Never flash official ADI `.frm` on clones.
- **USB ports:** Data/network port = USB OTG (`192.168.2.1` RNDIS / `usb:...` via `iio_info -s`, Ethernet `192.168.1.10`). `DEBUG` USB-C = FT2232 JTAG/serial (`/dev/ttyUSB1`, 115200) and direct `VCC5V` power input (same rail as JP5 pin 1, ≤ 5.5 V, no protection).
- **Power rule:** Never power Pluto through the Pi's OTG port (USB brownout `error -71` wedges Pi USB until reboot; never unbind `dwc_otg`). On a weak supply Pluto can drop off USB ~0.4 s after Pi Wi-Fi joins.
- **Reboot defaults:** Every Pluto reboot generates a new SSH host key and resets to 2400 MHz, `slow_attack` AGC, gain 71 (`df_live.configure` re-applies manual settings).
- **RX gain & baseband:** Manual gain range at 5.8 GHz is −10…62 dB; flat over 41–62 dB (gain-table step at ≤ 40). Baseband flat within 0.13 dB / 0.8° over ±9 MHz at 20 MS/s.
- **AD9361 quadrature tracking walk:** When a CW tone turns on after tracking settled on silence, RX1/RX2 quad regs (`0x170–0x173`) can walk up to ~0.35 dB (~0.5°) for ~5 min before snapping back. Rule for CW cals: keep source + Pluto running ≥ 5 min before measuring.
- **External LNA / limiters / filters:** Bench-tested 15 Oct (`docs/findings/plutosky_chain.md`) and intentionally **omitted** from the helmet — paper link budget without LNA already reaches ~3 km (CE) to horizon (FCC). Revisit only with field evidence.

## Dead RX2 Port (22 Nov 2026)

- Cabled splitter tests confirmed **RX2 is −22.9 dB below RX1** across 5.5–6.0 GHz even after swapping cables and wiggling the jack (damage inside balun or AD9363 RX2 input, ESD suspected).
- Consequence: **all antennas share RX1** through RF switches; RX2 is unused.

## Current 3-Antenna / 2-Switch Front End (25 Nov 2026)

- **Antennas:** 3× Maple Wireless 5.8 GHz patches (14 dBi claimed, ~40° H × 38° V, linear vertical, 60×68 mm, **DC-grounded 0 Ω center-to-shell** — never enable bias-tee / HackRF antenna power).
- **Switches (2× HMC849A SPDT, VCC = Pi 3V3, EN = GND):**
  - `SW1` (`GPIO17`, pin 11; `RFC` → Pluto `RX1`): `CTRL 0` (`--el-ctrl 0`) = elevation patch (+20° up); `CTRL 1` = `SW2 RFC`.
  - `SW2` (`GPIO24`, pin 18): `CTRL 0` = `az0` (**right** worn), `CTRL 1` = `az1` (**left** worn).
- **Pickup / leak verification (mandatory after any switch change):** Run `bench/switch_states.py --tone 0.5` and unscrew one antenna at a time; expect ≥ 15 dB drop (25 Nov el unscrew: **19 dB drop**, leak floor 6 dB SNR; foil shield on switch board fixed an earlier 11 dB leak, keep shield away from patch faces so it doesn't detune them).

## Calibration State (25–26 Nov 2026)

- **Upside-down table cal (`--upside-down`):** Helmet cannot sit upright on the table (CoM too high); calibrated upside down (`head_app.py cal --upside-down --no-imu ...`). Worn left/right mirroring verified live 25 Nov.
- **Active files (`cal/`):**
  - `head_{grid,curve,el}_20261126_0920.json`: FPV A8 5725 MHz band cal (gain 40, rows +10…+25, monotonic azimuth −22…+22°, slope 0.4–0.6 dB/°). On the Pi; `head_el_..._0920` only covers +6…+31° so lock always shows `U`.
  - `head_{grid,curve,el}_20261126_0921.json`: merged 6-row FPV grid (rows 0…+25, azimuth −32…+20°), rebuilt via `cal --regrid`. Laptop-only unless copied to Pi.
  - `head_el_worn_model_20261126.json`: worn field elevation model (`d_el` level zero = +8.08 dB measured in field, paper slope 0.3 dB/°); used via `helmet_scan.args` in 26 Nov field test ("pointer moves up and down").
- **Known RF issues (`docs/findings/three_antennas.md` §6–7):**
  - **Left fold-back / `az0` null:** `az0` has a null around +14…+20° left; past it `dDB` folds back toward 0 (and at 50° right `dDB` flips negative). Needs outdoor verification away from room reflections / physical check of what shadows `az0`.
  - **Flat elevation center:** Single +20° elevation patch has a 47° vertical beam (−16…+31°) peaking near −5° in the room; `d_el` is flat (5.7–7.2 dB) over −15…+5°, rising to +11…+20 dB above +17°. Motivated the 30 Nov move to a 4-antenna symmetric up/down pair (`lock-jitter-and-sp4t.md`).
  - **Open-buffer capture (`--fast-cap` / `--lock-ms 6`):** `python3-libiio` 0.26 on Pi, `kbufs=1` (fresh on first refill, RX1 only): fixed 3-ant update 0.40 s vs 0.95 s; FPV lock 6 ms read = 0.030 s USB + 0.037 s numpy = ~0.079 s/read.
