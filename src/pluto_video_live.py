#!/usr/bin/env python3
"""Live (burst) view of analog FPV video received on the Pluto, to judge replay/drone picture quality.

USB 2.0 cannot stream 20 MS/s, so each update captures --ms of RX1 at 20 MS/s in one buffer, decodes the first full
PAL field (fpv_video_decode.py) and shows it with quality numbers:
  band   band power 0.3-8 MHz either side of the centre (dBFS); SNR against --noise (dBFS at the same gain, e.g. from
         `pluto_band.py --label bg`), if given
  sync   share of the field's lines whose hsync was found where expected (100 % = clean; first to fail when weak)
Close the window or Ctrl+C to stop. --save DIR also writes each field as PNG.

    python3 src/pluto_video_live.py --gain 50 --noise -44.4
"""
import argparse
import os
import subprocess
import time

import matplotlib.pyplot as plt
import numpy as np

import fpv_video_decode as dec

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--uri", default="ip:192.168.2.1")
ap.add_argument("--freq", type=float, default=5665, help="MHz")
ap.add_argument("--gain", type=int, default=50, help="RX1 gain (manual)")
ap.add_argument("--ms", type=float, default=60, help="capture length per update (>= 3 fields = 60 ms)")
ap.add_argument("--noise", type=float, help="background band power at this gain, dBFS, for the SNR readout")
ap.add_argument("--mono", action="store_true")
ap.add_argument("--save", help="directory for PNGs of every field")
args = ap.parse_args()
FS = dec.FS


def attr(*a):
    return subprocess.run(["iio_attr", "-u", args.uri, *a], check=True, capture_output=True, text=True).stdout.strip()


def configure():
    attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(args.freq * 1e6)))
    attr("-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(FS)))
    attr("-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int(FS)))
    attr("-i", "-c", "ad9361-phy", "voltage0", "gain_control_mode", "manual")
    attr("-i", "-c", "ad9361-phy", "voltage0", "hardwaregain", str(args.gain))
    attr("-o", "-c", "ad9361-phy", "voltage0", "hardwaregain", "-89.75")
    attr("-o", "-c", "ad9361-phy", "voltage1", "hardwaregain", "-89.75")
    attr("-c", "ad9361-phy", "altvoltage1", "powerdown", "1")  # TX LO off


def capture(n):
    raw = subprocess.run(["iio_readdev", "-u", args.uri, "-b", str(n), "-s", str(n), "cf-ad9361-lpc",
                          "voltage0", "voltage1"], check=True, capture_output=True, timeout=20).stdout
    d = np.frombuffer(raw, np.int16).reshape(-1, 2).astype(np.float32) / 2048
    iq = d[:, 0] + 1j * d[:, 1]
    return iq - iq.mean()


def band_dbfs(iq, nf=4096):
    win = np.hanning(nf)
    X = np.fft.fftshift(np.fft.fft(iq[: len(iq) // nf * nf].reshape(-1, nf) * win, axis=1), axes=1)
    p = np.mean(np.abs(X) ** 2, axis=0) / (nf * np.sum(win ** 2))
    f = np.abs((np.arange(nf) - nf / 2) * FS / nf / 1e6)
    return 10 * np.log10(p[(f >= 0.3) & (f <= 8)].sum()), float(np.abs(iq).max())


def sync_share(v, starts):
    """Share of lines with a real hsync edge at the expected position (the grid fills in missing ones)."""
    sm = np.convolve(v, np.ones(10) / 10, mode="same")
    tip, mid = np.percentile(sm, 1), np.percentile(sm, 50)
    s, ln = dec.low_runs(sm, tip + 0.4 * (mid - tip))
    hs = s[(ln > 60) & (ln < 130)]
    j = np.searchsorted(hs, starts - 3)
    j = np.clip(j, 0, len(hs) - 1)
    return float(np.mean(np.abs(hs[j] - starts) <= 3)) if len(hs) else 0.0


configure()
if args.save:
    os.makedirs(args.save, exist_ok=True)
plt.ion()
fig, ax = plt.subplots(figsize=(9, 7.5))
fig.canvas.manager.set_window_title("Pluto FPV live")
im = None
n = int(args.ms * 1e-3 * FS)
k = 0
try:
    while plt.fignum_exists(fig.number):
        t0 = time.time()
        iq = capture(n)
        band, peak = band_dbfs(iq)
        v = dec.demod_iq(iq)
        try:
            fields, black, white = dec.find_lines(v)
        except Exception:          # no signal: nothing to find
            fields = []
        snr = f"  SNR {10 * np.log10(max(10 ** ((band - args.noise) / 10) - 1, 1e-6)):.1f} dB" if args.noise is not None else ""
        if fields:
            f0 = fields[0]
            img = dec.render_mono(v, f0, black, white) if args.mono else dec.render_colour(v, f0, black, white)
            img = np.repeat(img, 2, axis=0)
            sync = f"sync {100 * sync_share(v, f0):.0f} %"
        else:
            img = np.zeros((2 * dec.FIELD_LINES, dec.WIDTH, 3), np.uint8)
            sync = "NO FIELD"
        clip = "  CLIP!" if peak >= 0.99 else ""
        title = f"band {band:.1f} dBFS{snr}  |  {sync}  |  gain {args.gain}  peak {peak:.2f}{clip}  |  {time.time() - t0:.2f} s"
        if im is None:
            im = ax.imshow(img, cmap="gray" if img.ndim == 2 else None, vmin=0, vmax=255)
            ax.axis("off")
        else:
            im.set_data(img)
        ax.set_title(title, fontsize=10)
        print(title, flush=True)
        if args.save and fields:
            plt.imsave(os.path.join(args.save, f"field_{k:04d}.png"), img, cmap="gray" if img.ndim == 2 else None)
        k += 1
        plt.pause(0.01)
except KeyboardInterrupt:
    pass
