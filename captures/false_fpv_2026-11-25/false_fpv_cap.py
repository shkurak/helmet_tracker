"""Pi, 25 Nov: what the false FPV entries near the Mavic look like. Per frequency, N pairs of 12 ms captures on RX1,
az0 then az1 through the switches (as scan's SwitchedRx). Saves per-capture features (whole-capture band SNR, band
SNR per 1 ms block, CP contrast, power) for all, and the raw samples of the first few pairs.
Run from ~/mavic_finder (helmet-scan service stopped): python3 captures/false_fpv_2026-11-25/false_fpv_cap.py OUTDIR URI [MHz,...]"""
import json, subprocess, sys, time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, 'src')
import df_live

out, uri = Path(sys.argv[1]), sys.argv[2]
out.mkdir(parents=True, exist_ok=True)
FS, N_PAIRS, N_RAW = 20e6, 30, 4
FREQS = tuple(float(v) for v in sys.argv[3].split(",")) if len(sys.argv) > 3 else (5797.9, 5805.0, 5725.0)
a = SimpleNamespace(uri=uri, fc=FREQS[0], fs=20, rfbw=20, gain=56)
df_live.configure(a)
n = int(12e-3 * FS)
sw1, sw2 = df_live.RfSwitch(17, '1'), df_live.RfSwitch(24, '0')    # sw1 = 1: the azimuth pair (el antenna at 0)

f = np.abs(np.fft.fftfreq(df_live.BAND_NF, 1 / FS)) / 1e6
band = (f >= df_live.BAND[0]) & (f <= df_live.BAND[1])
noise = (f >= df_live.BAND_NOISE[0]) & (f <= df_live.BAND_NOISE[1])


def blocks(x, k=12):
    """band SNR (dB, 0 = nothing) of each 1 ms block"""
    r = []
    for b in np.array_split(x - x.mean(), k):
        p = df_live.psd(b)
        r.append(df_live.db(p[band].mean() / np.median(p[noise])))
    return r


feats, raw = [], {}
for fc in FREQS:
    df_live.attr(uri, "-c", "ad9361-phy", "altvoltage0", "frequency", str(int(round(fc * 1e6))))
    time.sleep(0.1)
    for k in range(N_PAIRS):
        for ant in (0, 1):
            sw2.set(ant)
            x = df_live.capture(a, n)[0]
            t = time.time()
            mb = df_live.measure_band(x, x, FS)
            cp = df_live.measure_cp(x, x, FS)
            feats.append(dict(fc=fc, pair=k, ant=ant, t=round(t, 3), snr=round(mb['snr1'], 2),
                              blocks=[round(v, 2) for v in blocks(x)], contrast=round(cp['contrast'], 2),
                              p_dbfs=round(df_live.db(np.mean(np.abs(x - x.mean()) ** 2)), 2)))
            if k < N_RAW:
                raw[f'f{fc:.1f}_p{k}_a{ant}'] = (np.c_[x.real, x.imag] * 2048).round().astype(np.int16)
    print(fc, 'done', flush=True)
(out / 'features.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in feats))
np.savez_compressed(out / 'raw_first4.npz', **raw)
sw1.close(); sw2.close()
print('saved', out)
