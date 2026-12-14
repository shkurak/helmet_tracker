# Parked / Future Research Tracks

Preserved concisely so past research isn't lost if revisited. Do not start work on these unless the user asks.

## 1. ESP32-C5 Raw IQ & Phase-Coherent 5.8 GHz Array (`docs/plans/esp32_c5_coherent.md`)

- **Fact:** ESP32 chips *can* capture raw 10-bit IQ via [ESPARGOS `esp-sdr`](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0, snapshots ≤ 16,380 samples into SRAM, uncalibrated gain). **ESP32-C5** is the only variant covering 5 GHz (4.8–6.0 GHz, 4–80 MS/s over USB Serial/JTAG).
- **Verified bench client (`experiments/esp_sdr_wifi.py`, 29 Oct):** ~16 snapshots/s of 16,380 samples @ 20 MS/s on XIAO ESP32-C5.
  - **Pitfall:** Default analog `BANDWIDTH` is wide open (~48 MHz), causing severe neighbor aliasing at 20 MS/s — always set `BANDWIDTH 18`.
  - Waveform scores verified: OFDM CP 0.6–0.94, 802.11b DSSS ~0.95, noise ~0.05.
- **Coherent array plan (2 steps, not started):**
  1. Single-board crystal rework on XIAO ESP32-C5: feed external 48 MHz TCXO into `XTAL_P` (C5 supports 48 MHz only; **production boards have a metal RF shield can over chip + 1.6×1.2 mm crystal X1** that is missing from the KiCad files in `reference/Seeed_Studio_XIAO_ESP32C5/` — remove shield can first).
  2. Custom PCB with bare C5 chips sharing one 48 MHz TCXO + switched phase reference (PLL phase randomizes on every retune/reset, so phase cal runs per retune).

## 2. 180°+ Coverage via Switched Sectors (`docs/plans/coverage_180.md`)

- 31 Oct analysis showed single-pair amplitude + phase fingerprinting is ambiguous across wide angles (`0°` vs `+70°`, `+15°` vs `+30°`, `+40°` vs `+90°`), so phase alone cannot unwrap fold-back — it only flags possible folds.
- Widening instantaneous helmet coverage beyond ±25–30° requires either additional switched patch sectors (~40° spacing) or deliberate head-turn scanning assisted by the Pi BMI160 IMU (`src/imu_pi.py`).
