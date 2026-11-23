"""Capture one gap-free buffer (105 ms) from the Pluto and test it for the Mavic link fingerprint:
spectrum rise over a no-signal baseline, burst duty and the 10 ms frame autocorrelation.
The first run with a new --base file saves that capture as the baseline (take it with the source off).

  python3 legacy/early_rf_2026-10/pluto_check.py --rx 1 --fc 2472 --gain 30 --base base2472.npy
"""
import argparse
import os
import subprocess

import numpy as np

URI = "ip:192.168.2.1"
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--gain", type=int, default=50)
ap.add_argument("--fc", type=float, default=5819.5, help="MHz")
ap.add_argument("--rx", type=int, default=1, choices=(1, 2))
ap.add_argument("--base", default="pluto_base_psd.npy")
a = ap.parse_args()
FC, FS, GAIN = a.fc * 1e6, 20e6, a.gain
N = 2 * 1024 * 1024  # one DMA buffer, 105 ms at 20 MS/s with both RX channels, contiguous


def attr(*a):
    subprocess.run(["iio_attr", "-u", URI, *a], check=True, capture_output=True)


attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(FC)))
attr("-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(FS)))
attr("-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int(FS)))
for ch in ("voltage0", "voltage1"):
    attr("-i", "-c", "ad9361-phy", ch, "gain_control_mode", "manual")
    attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(GAIN))
raw = subprocess.run(["iio_readdev", "-u", URI, "-b", str(N), "-s", str(N), "cf-ad9361-lpc", "voltage0", "voltage1", "voltage2", "voltage3"],
                     check=True, capture_output=True).stdout
d = np.frombuffer(raw, np.int16).reshape(-1, 4).astype(np.float32)[:, 2 * (a.rx - 1):2 * a.rx]
x = (d[:, 0] + 1j * d[:, 1]) / 2048
print(f"RX{a.rx} {FC / 1e6:.1f} MHz gain {GAIN} dB, {len(x)} samples, peak {np.abs(x).max():.2f} FS, "
      f"clip {(np.abs(d) >= 2047).mean() * 100:.3f}%, mean {10 * np.log10(np.mean(np.abs(x) ** 2)):.1f} dBFS")

# spectrum: occupied width at 3 dB over the median floor of the band edges
nf = 2048
seg = x[: len(x) // nf * nf].reshape(-1, nf) * np.blackman(nf)
psd = 10 * np.log10(np.fft.fftshift(np.mean(np.abs(np.fft.fft(seg, axis=1)) ** 2, axis=0)))
f = (np.arange(nf) - nf / 2) * FS / nf / 1e6
psd = np.convolve(psd, np.ones(20) / 20, "same")
if not os.path.exists(a.base):
    np.save(a.base, psd)
    print("saved this capture as the no-signal baseline spectrum")
rise = psd - np.load(a.base)
mid = np.abs(f) < 9.8
occ = f[mid][rise[mid] > 3]
if len(occ):
    print(f"spectrum: up to {rise[mid].max():+.1f} dB over baseline, >3 dB across "
          f"{FC / 1e6 + occ.min():.1f}-{FC / 1e6 + occ.max():.1f} MHz ({occ.max() - occ.min():.1f} MHz)")
else:
    print(f"spectrum: no rise >3 dB over baseline (max {rise[mid].max():+.1f} dB)")

# bursts: 10 us power bins
p = np.abs(x[: len(x) // 200 * 200].reshape(-1, 200)) ** 2
pdb = 10 * np.log10(p.mean(axis=1))
nfl = np.percentile(pdb, 10)
on = pdb > nfl + 6
print(f"bursts: floor {nfl:.1f} dBFS, bursts {np.percentile(pdb, 90) - nfl:+.1f} dB (p90), duty {on.mean() * 100:.1f}%")
env = on.astype(float) - on.mean()
for ms in (5, 10, 20):
    lag = ms * 100
    c = np.dot(env[:-lag], env[lag:]) / np.dot(env, env) if env.any() else 0
    print(f"  autocorr {ms:2d} ms: {c:.2f}")
