"""Quick stats of a HackRF .cs8 capture (20 Msps): length, level, clipping, spectrum, level over time."""
import sys
import numpy as np

FS = 20e6
N = 4096
CH = 2_000_000  # samples per chunk = 100 ms

path = sys.argv[1]
mm = np.memmap(path, dtype=np.int8, mode="r")
ns = len(mm) // 2
print(f"{path}: {ns} samples = {ns / FS:.2f} s")

peak = 0.0
clip = 0
dc = np.zeros(2)
psd = np.zeros(N)
nfft = 0
rms = []
win = np.hanning(N).astype(np.float32)
for s in range(0, ns - CH + 1, CH):
    x = np.asarray(mm[2 * s:2 * (s + CH)], dtype=np.float32)
    clip += int((np.abs(x) >= 127).sum())
    dc += [x[0::2].sum(), x[1::2].sum()]
    iq = x[0::2] + 1j * x[1::2]
    a2 = (iq.real ** 2 + iq.imag ** 2)
    peak = max(peak, float(np.sqrt(a2.max())))
    rms.append(float(np.sqrt(a2.mean())))
    blk = iq[: (CH // N) * N].reshape(-1, N) * win
    psd += (np.abs(np.fft.fft(blk, axis=1)) ** 2).sum(0)
    nfft += blk.shape[0]

nused = len(rms) * CH
print(f"peak |IQ| {peak:.0f}/127   rms {np.mean(rms):.1f}   clipped values {clip} ({clip / (2 * nused):.1e})")
print(f"DC I,Q {dc[0] / nused:+.2f} {dc[1] / nused:+.2f}")
print(f"rms per 100 ms: min {min(rms):.1f}  max {max(rms):.1f}")
P = 10 * np.log10(np.fft.fftshift(psd / nfft))
f = (np.arange(N) - N / 2) * FS / N / 1e6
print("spectrum, median per 2 MHz slice (dB, arbitrary ref):")
for lo in range(-10, 10, 2):
    m = (f >= lo) & (f < lo + 2)
    print(f"  {lo:+3d}..{lo + 2:+3d} MHz: {np.median(P[m]):6.1f}  max {P[m].max():6.1f}")
