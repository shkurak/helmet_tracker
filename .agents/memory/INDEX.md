# Project Memory Index

Curated, current-state technical memory for all AI coding agents working in `mavic_finder`. Read [AGENTS.md](../../AGENTS.md) first for architecture, sign conventions, safety rules, and commands; open individual files below when working on that subsystem.

| File | Scope |
|---|---|
| [helmet-rf-and-calibration.md](helmet-rf-and-calibration.md) | Dead RX2, 3-ant 2×HMC849A RX1 wiring & leak baseline, PlutoSky R2 board/gain/AD9361 quirks, upside-down cal results, az0 null |
| [scan-and-osd.md](scan-and-osd.md) | Blind 5.8 GHz scan, burst rejection, `--lock-ms 6`, active AGC hunting bug, MSP OSD, BMI160, Pi boot service |
| [lock-jitter-and-sp4t.md](lock-jitter-and-sp4t.md) | 27 Nov PAL picture-modulation dDB jitter finding, interleaved capture plan, parked Pluto-side C daemon, 30 Nov HMC7992 SP4T 4-ant upgrade |
| [calibration-table.md](calibration-table.md) | Wireless ESP32-C3 pan/tilt calibration table (UDP, OTA, servo limits, upside-down helmet tilt map, linkage play, safety rules) |
| [rf-targets-and-replays.md](rf-targets-and-replays.md) | Mavic 3 O3 CP fingerprint, analog FPV E3 5665 MHz captures, HackRF replay calibration & simulated distance levels |
| [android-hackrf-tx.md](android-hackrf-tx.md) | Android `mavicfinder.hackrftx` TX/logger app: Gradle offline build, modes, `adb` intents, USB throughput ceiling, MIUI quirks |
| [cad-and-printing.md](cad-and-printing.md) | OpenSCAD nightly (Manifold), Bambu Lab A1 + supports, M3×8/12/20 DIN 912 socket counterbore rules, panel/Pluto dimensions |
| [future-tracks.md](future-tracks.md) | Parked future tracks: ESP32-C5 ESPARGOS raw IQ / shared-TCXO coherent plan, 180° switched-panel notes |

*Local machine & personal preferences (SSH aliases, Wi-Fi profiles, sourcing, account rules):* see gitignored [../local.md](../local.md) if present.
