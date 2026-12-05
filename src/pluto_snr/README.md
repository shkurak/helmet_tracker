# `pluto_snr` — PlutoSky R2 Local libiio SNR & Mavic CP Daemon

Single-file C + ARM NEON daemon (`pluto_snr.c`) running directly on the PlutoSky R2 (Zynq-7020 dual Cortex-A9, glibc 2.25, `/usr/lib/libiio.so.0.25`) so RX1 samples stay over local DMA instead of crossing USB 2.0.

## Safety & Hardware Rules
- Enables **RX1 only** (`voltage0`, `voltage1` on `cf-ad9361-lpc`), `kbufs = 1` (RX2 is hardware-dead).
- Never touches TX or TX LO.
- Loads `libiio` via `dlopen()` at runtime (no sysroot/headers needed at cross-compile time).

## Build
```bash
# Native x86_64 host binary (for offline verification)
make -C src/pluto_snr host

# ARMv7 hard-float + NEON binary targeting Pluto's exact glibc 2.25 ABI (using zig cc)
make -C src/pluto_snr pluto ZIG=/path/to/zig
```

## Offline Accuracy Verification
```bash
python3 src/pluto_snr/bench_udp.py --verify src/pluto_snr/pluto_snr_host
```

## Deploy & Benchmark on PlutoSky R2
```bash
# Dual-core Zynq-7020 (permanent: fw_setenv maxcpus 2; requires external 5 V on DEBUG USB-C)
sshpass -p analog ssh root@192.168.2.1 'fw_setenv maxcpus 2'

# Copy binary to tmpfs (/tmp)
sshpass -p analog scp src/pluto_snr/pluto_snr_arm root@192.168.2.1:/tmp/pluto_snr

# Local DMA + NEON DSP + 2-thread pipelined benchmark
sshpass -p analog ssh root@192.168.2.1 '/tmp/pluto_snr --bench --iters 50'

# Start UDP server (port 5800, 2-thread pipelined)
sshpass -p analog ssh root@192.168.2.1 '/tmp/pluto_snr --port 5800 --pipe'

# End-to-end UDP benchmark from PC/Pi
python3 src/pluto_snr/bench_udp.py --host 192.168.2.1 --port 5800 --iters 100
python3 src/pluto_snr/bench_udp.py --host 192.168.2.1 --port 5800 --iters 100 --pipe
```

## Measured Live Performance (4 Dec 2026, PlutoSky R2, external 5 V on DEBUG USB-C)
- **Local DMA (`kbufs=1`, RX1-only, 20 MS/s):** `+40–42 µs` fixed overhead (`1.04 ms` for 1 ms, `2.04 ms` for 2 ms, `6.04 ms` for 6 ms, `12.04 ms` for 12 ms).
- **USB-Ethernet RTT (`192.168.2.1`):** `0.29 ms` avg.
- **End-to-end UDP throughput (PC ↔ Pluto):**
  - FPV `1 ms` (`nfft=256`): `4.71 ms` (`212 cap/s`) 1-core seq / **`2.65 ms` (`378 cap/s`)** 2-core pipe
  - FPV `1 ms` (`nfft=512`): `5.01 ms` (`200 cap/s`) 1-core seq / **`2.96 ms` (`338 cap/s`)** 2-core pipe
  - FPV `2 ms` (`nfft=512`): `9.34 ms` (`107 cap/s`) 1-core seq / **`5.80 ms` (`173 cap/s`)** 2-core pipe
  - FPV `6 ms` (`nfft=512`): `25.71 ms` (`39 cap/s`) 1-core seq / **`17.12 ms` (`58 cap/s`)** 2-core pipe
  - Mavic O3 CP `12 ms`: `44.49 ms` (`22.5 cap/s`) 1-core seq / **`25.78 ms` (`39 cap/s`)** 2-core pipe
- **Accuracy vs `df_live.py` (verified on Pluto ARM NEON):** FPV `nfft=4096` `0.0000 dB`, `nfft=512` max `|dDDB|` `0.110 dB`, Mavic O3 CP `0.0000` diff on contrast, `cp_p1`, and CFO.
- **Pipelined `PlutoSnrClient` (`CMD_FLAG_DMA_ACK` + `CMD_FPV_OFF` + `CMD_SPEC`, live PlutoSky R2, `nfft=512`):**
  - `fpv_off_3ant_1ms_x3` (9 caps, Offset-LO +4 MHz, median): **`29.05 ms` (`34.4 Hz`, p90 `29.13 ms`)**
  - `fpv_off_4ant_1ms_x3` (12 caps, Offset-LO +4 MHz, median): **`38.08 ms` (`26.3 Hz`, p90 `38.20 ms`)**
  - `fpv_4ant_1ms_x2` (8 caps, all 4 ant × 2): **`25.93 ms` (`38.6 Hz`, p90 `26.09 ms`)**
  - `mav_4ant_12ms` (4 caps, all 4 ant O3 CP): **`122.27 ms` (`8.2 Hz`, p90 `122.63 ms`)**
  - Full 18-step 5.8 GHz blind band sweep (`CMD_SPEC` 12 ms): **`1.67 s`** (2-ant) / **`2.32 s`** (3-ant `L, C, R`) vs ~17 s USB `iio_readdev`.

## Binary UDP Protocol (little-endian, port 5800)
- **Request (`28 B`, `<IIBBHQiI`):** `magic (0x50534E52), seq, cmd, ant_id, nfft, freq_hz, gain_db, n_samples`
  - `cmd` low 7 bits: `1=FPV`, `2=MAVIC`, `3=PING`, `4=SET_ONLY`, `6=SPEC` (FPV band + 72-bin 250 kHz spectrum over `[-9, +9] MHz` + 12-block `steady` fraction in `contrast`), `7=FPV_OFF` (offset-LO FPV: Pluto tuned to `fc + 4.0 MHz`, band `[-8.5, +0.5] MHz` minus `|f| < 0.12 MHz`, noise `[+3.5, +9.0] MHz` — dodges Pluto DC notch and cuts picture fluctuation 7–10×).
  - `cmd` bit 7 (`0x80`, `CMD_FLAG_DMA_ACK`): Pluto Core 0 immediately sends a `48 B` `CMD_DMA_DONE (5)` reply right after `iio_buffer_refill()` completes so the Pi can flip the HMC7992 RF switch safely while Core 1 runs NEON DSP in parallel.
- **Reply (`48 B`, `<IIBBhffffIIfff`):** `magic, seq, cmd, ant_id, status, band_db, noise_db, snr_db, peak, cap_us, dsp_us, contrast, cfo_hz, cp_p1`
- **`CMD_SPEC` Reply (`336 B`):** `48 B` header + `72 × float32` linear mean PSD bins (`[-9, +9] MHz`, 250 kHz/bin).

## Python Client (`client.py`)
- `PlutoSnrClient`: `ping()`, `set_config()`, `capture_one()`, and `capture_batch(..., pipelined=True)` (uses `CMD_FLAG_DMA_ACK` + `CMD_DMA_DONE` to overlap Pi GPIO switching, Pluto Core 0 DMA, and Pluto Core 1 NEON DSP safely).
- `PlutoSnrScanRx`: drop-in `band_scan` / `head_app.py scan` receiver adapter (`sweep_step`, `dwell_fpv`, `dwell_mavic`, `lock_burst`) with zero raw IQ over USB 2.0.
