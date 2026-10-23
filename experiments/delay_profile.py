"""Delay profile from a frequency-mode pattern_sweep reading: power ripple per channel and the RX2/RX1 ratio."""
import json, sys
import numpy as np
label = sys.argv[1]
rows = [json.loads(l) for l in open("logs/pattern_sweep.jsonl") if f'"label": "{label}"' in l]
f = np.array([q["f"] for q in rows[0]["per"]])
P1 = np.mean([[q["p1"] for q in r["per"]] for r in rows], 0)
P2 = np.mean([[q["p2"] for q in r["per"]] for r in rows], 0)
ph = np.angle(np.mean([np.exp(1j * np.radians([q["phase"] for q in r["per"]])) for r in rows], 0))
c, df = 299.792458, (f[1] - f[0])  # m/us, MHz
print(f"{len(f)} freqs {f[0]:g}-{f[-1]:g} MHz, path resolution {c/(f[-1]-f[0]):.2f} m, alias at {c/df/2:.1f} m (power) / {c/df:.1f} m (ratio)")
print("\nf      P1dB   P2dB  dDB   phase")
for i in range(0, len(f), 5):
    print(f"{f[i]:.0f} {10*np.log10(P1[i]):6.1f} {10*np.log10(P2[i]):6.1f} {10*np.log10(P1[i]/P2[i]):+5.1f} {np.degrees(ph[i]):+6.0f}")
N = 1024
w = np.hanning(len(f))
d = np.fft.rfftfreq(N, df) * c  # path difference axis, m (power ripple: rfft of real data)
def peaks(x, axis, n=6, mind=0.6):
    out, idx = [], np.argsort(x)[::-1]
    for i in idx:
        if axis[i] < mind: continue
        if all(abs(axis[i] - axis[j]) > 0.8 for j in out): out.append(i)
        if len(out) == n: break
    return out
for name, P in (("RX1", P1), ("RX2", P2)):
    x = P / P.mean() - 1
    A = np.abs(np.fft.rfft(x * w, N)) / w.sum() * 2  # ripple amplitude = 2|a| for a reflection a << 1
    print(f"\n{name}: power ripple {10*np.log10(P.max()/P.min()):.1f} dB p-p; strongest path differences (m): "
          + ", ".join(f"{d[i]:.1f} (refl ~{20*np.log10(max(A[i]/2,1e-6)):.0f} dB)" for i in peaks(A, d)))
# complex RX2/RX1 ratio: coherent between the channels, so its delay axis is signed
R = np.sqrt(P2 / P1) * np.exp(1j * ph)
k = np.polyfit(f, np.unwrap(ph), 1)[0]  # rad/MHz: inter-channel delay (cables + geometry)
print(f"\nRX2/RX1 phase slope {np.degrees(k):+.2f} deg/MHz = {k/(2*np.pi)*1e3:+.2f} ns ({k/(2*np.pi)*c:+.2f} m)")
Rd = R * np.exp(-1j * k * f)
Rd = Rd / Rd.mean() - 1
D = np.fft.fftshift(np.fft.fft(Rd * w, N)) / w.sum()
dd = np.fft.fftshift(np.fft.fftfreq(N, df)) * c
print("ratio, strongest components (m, + = later in RX2 side): "
      + ", ".join(f"{dd[i]:+.1f} ({20*np.log10(abs(D[i])):.0f} dB)" for i in peaks(np.abs(D), np.abs(dd))))
