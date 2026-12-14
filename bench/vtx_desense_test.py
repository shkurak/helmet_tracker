#!/usr/bin/env python3
"""VTX out-of-band desensitization & blocking test on PlutoSky R2 (RX1 + HMC7992 SP4T).

Measures victim channel signal power, adjacent noise floor, and ADC peak on RX1 using Offset-LO
(+4 MHz by default, matching production head_app.py). Logs every run to a JSONL file and
compares against earlier 'baseline' (both VTX off) and 'r1_only' (victim on, interferer off)
runs at the same frequency, gain, and antenna.

Typical workflow on the helmet Pi (stop helmet-scan and pluto_snr first):
    python3 bench/vtx_desense_test.py --label baseline
    python3 bench/vtx_desense_test.py --label r1_only
    python3 bench/vtx_desense_test.py --label e8_25mW
    python3 bench/vtx_desense_test.py --label e8_500mW --e8-mhz 5945 --e8-gain 10
"""
import argparse
import datetime
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
import df_live  # noqa: E402

FS = 20e6
NF = 4096
WIN = np.hanning(NF).astype(np.float32)
WIN_SUM_SQ = float(np.sum(WIN ** 2))
# Effective noise bandwidth of one 4096-pt Hann bin (Hz)
ENBW_HZ = FS * WIN_SUM_SQ / (float(np.sum(WIN)) ** 2)
SP4T_BITS = ((0, 0), (1, 0), (0, 1), (1, 1))


def find_pluto_uri():
    out = subprocess.run(["iio_info", "-s"], check=True, capture_output=True, text=True).stdout
    for tok in out.split():
        if tok.startswith("[usb:") and tok.endswith("]"):
            return tok[1:-1]
    for tok in out.split():
        if tok.startswith("[ip:") and tok.endswith("]"):
            return tok[1:-1]
    raise RuntimeError("No Pluto found in `iio_info -s`")


def select_sp4t(pins, sp4t_map, ant):
    if not pins:
        return []
    names = [s.strip().upper() for s in sp4t_map.split(",")]
    ant_u = ant.strip().upper()
    if ant_u not in names:
        raise ValueError(f"Antenna {ant!r} not in --sp4t-map {names}")
    idx = names.index(ant_u)
    a_val, b_val = SP4T_BITS[idx]
    sw_a = df_live.RfSwitch(pins[0], str(a_val))
    sw_b = df_live.RfSwitch(pins[1], str(b_val))
    sw_a.set(a_val)
    sw_b.set(b_val)
    time.sleep(0.01)
    return [sw_a, sw_b]


def configure_rx1(cap, lo_mhz, gain_db, rf_bw_hz=18e6):
    cap.set_attr("ad9361-phy", "altvoltage1", "powerdown", 1, output=True)
    cap.set_attr("ad9361-phy", "voltage0", "hardwaregain", -89.75, output=True)
    cap.set_attr("ad9361-phy", "voltage0", "sampling_frequency", int(FS), output=False)
    cap.set_attr("ad9361-phy", "voltage0", "rf_bandwidth", int(rf_bw_hz), output=False)
    cap.set_attr("ad9361-phy", "altvoltage0", "frequency", int(round(lo_mhz * 1e6)), output=True)
    cap.set_attr("ad9361-phy", "voltage0", "gain_control_mode", "manual", output=False)
    cap.set_attr("ad9361-phy", "voltage0", "hardwaregain", int(gain_db), output=False)
    time.sleep(0.05)


def measure_channel(cap, offset_mhz, caps, n_samp):
    f_mhz = np.fft.fftshift(np.fft.fftfreq(NF, 1.0 / FS)) / 1e6
    # Victim signal sits at -offset_mhz in baseband; integrate +/- 3.5 MHz excluding DC (|f| < 0.4 MHz)
    sig_mask = (np.abs(f_mhz + offset_mhz) <= 3.5) & (np.abs(f_mhz) >= 0.4)
    # Clean noise reference on the opposite side of DC from the victim
    if offset_mhz >= 0:
        noise_mask = (f_mhz >= 2.0) & (f_mhz <= 8.0)
    else:
        noise_mask = (f_mhz >= -8.0) & (f_mhz <= -2.0)

    n_sig_bins = int(sig_mask.sum())
    sig_bw_hz = n_sig_bins * (FS / NF)

    sig_totals = []
    noise_meds = []
    peaks = []
    clips = []

    # Flush one buffer after tuning/gain change
    cap.read(fresh=True)
    for _ in range(caps):
        x, _ = cap.read(fresh=False)
        peaks.append(float(np.max(np.abs(x))))
        clips.append(float(np.mean((np.abs(x.real) >= 0.995) | (np.abs(x.imag) >= 0.995))))
        x = x - np.mean(x)
        m = (len(x) // NF) * NF
        frames = x[:m].reshape(-1, NF) * WIN
        X = np.fft.fftshift(np.fft.fft(frames, axis=1), axes=1)
        # Power per FFT bin in full-scale^2 units (Parseval: sum(p) == mean(|x|^2))
        p = np.mean(np.abs(X) ** 2, axis=0) / (NF * WIN_SUM_SQ)
        sig_totals.append(float(np.sum(p[sig_mask])))
        # Median bin power in reference window (Hann median-to-mean correction for Rayleigh/chi2)
        # With >=16 averaged frames, median/mean bias is <0.15 dB and rejects stray CW spurs
        noise_meds.append(float(np.median(p[noise_mask])))

    p_sig_tot = float(np.median(sig_totals))
    p_bin_noise = float(np.median(noise_meds))
    p_noise_band = p_bin_noise * n_sig_bins
    p_sig_net = max(p_sig_tot - p_noise_band, 1e-15)
    snr_lin = p_sig_net / max(p_noise_band, 1e-15)
    noise_psd_hz = p_bin_noise / (FS / NF)

    return {
        "sig_total_dbfs": round(10.0 * math.log10(max(p_sig_tot, 1e-15)), 2),
        "sig_net_dbfs": round(10.0 * math.log10(p_sig_net), 2),
        "noise_band_dbfs": round(10.0 * math.log10(max(p_noise_band, 1e-15)), 2),
        "noise_dbfs_hz": round(10.0 * math.log10(max(noise_psd_hz, 1e-18)), 2),
        "snr_db": round(10.0 * math.log10(max(snr_lin, 1e-15)), 2),
        "sig_spread_db": round(10.0 * math.log10(
            max(np.percentile(sig_totals, 90), 1e-15) / max(np.percentile(sig_totals, 10), 1e-15)
        ), 2),
        "noise_spread_db": round(10.0 * math.log10(
            max(np.percentile(noise_meds, 90), 1e-15) / max(np.percentile(noise_meds, 10), 1e-15)
        ), 2),
        "peak": round(max(peaks), 3),
        "clip": round(max(clips), 5),
        "sig_bw_mhz": round(sig_bw_hz / 1e6, 2),
    }


def load_latest(log_path, label, freq, gain, ant):
    if not log_path.exists():
        return None
    found = None
    with open(log_path) as fh:
        for line in fh:
            if not line.strip():
                continue
            row = json.loads(line)
            if (row.get("label") == label
                    and abs(row.get("freq_mhz", 0) - freq) < 0.1
                    and row.get("gain_db") == gain
                    and row.get("ant") == ant):
                found = row
    return found


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--uri", default=None, help="Pluto IIO URI (default: auto-detect via iio_info -s)")
    ap.add_argument("--freq", type=float, default=5658.0, help="Victim frequency MHz (default: R1 5658)")
    ap.add_argument("--offset", type=float, default=4.0, help="LO offset MHz (default: +4.0)")
    ap.add_argument("--gain", type=int, default=56, help="Pluto RX1 manual gain dB (default: 56)")
    ap.add_argument("--switch-sp4t", type=int, nargs=2, default=[17, 27], metavar=("A", "B"),
                    help="HMC7992 SP4T GPIO pins A B (default: 17 27; pass --no-switch to skip)")
    ap.add_argument("--no-switch", action="store_true", help="Do not touch Pi GPIOs")
    ap.add_argument("--sp4t-map", default="U,R,L,C", help="SP4T RF1..RF4 map (default: U,R,L,C)")
    ap.add_argument("--ant", default="C", help="Antenna port to select (default: C)")
    ap.add_argument("--caps", type=int, default=20, help="Captures per measurement (default: 20)")
    ap.add_argument("--n", type=int, default=65536, help="Samples per capture (default: 65536)")
    ap.add_argument("--label", required=True, help="Run label (e.g. baseline, r1_only, e8_25mW, e8_500mW)")
    ap.add_argument("--baseline", default="baseline", help="Baseline label for ΔN (default: baseline)")
    ap.add_argument("--ref", default="r1_only", help="Victim-only reference label for ΔS/ΔSNR (default: r1_only)")
    ap.add_argument("--e8-mhz", type=float, default=None, help="Optional interferer freq MHz to also measure carrier")
    ap.add_argument("--e8-gain", type=int, default=10, help="Low RX gain dB for --e8-mhz carrier check (default: 10)")
    ap.add_argument("--sweep", default=None, help="Comma-separated MHz list to sweep (e.g. 5658,5695,5732,5769,5806,5843,5880,5900)")
    ap.add_argument("--log", default="logs/vtx_desense.jsonl", help="Output JSONL log path")
    args = ap.parse_args()

    uri = args.uri or find_pluto_uri()
    ant = "none" if args.no_switch else args.ant.upper()
    switches = [] if args.no_switch else select_sp4t(args.switch_sp4t, args.sp4t_map, ant)
    freqs = [float(x) for x in args.sweep.split(",")] if args.sweep else [args.freq]

    cap = df_live.FastCapture(uri, args.n, kbufs=1, rx1_only=True)
    results = []
    e8_res = None
    try:
        for f_mhz in freqs:
            lo_mhz = f_mhz + args.offset
            configure_rx1(cap, lo_mhz, args.gain)
            m = measure_channel(cap, args.offset, args.caps, args.n)
            results.append((f_mhz, lo_mhz, m))

        if args.e8_mhz is not None:
            configure_rx1(cap, args.e8_mhz + args.offset, args.e8_gain)
            e8_res = measure_channel(cap, args.offset, max(5, args.caps // 2), args.n)
            e8_res["freq_mhz"] = args.e8_mhz
            e8_res["gain_db"] = args.e8_gain
    finally:
        cap.close()
        for sw in switches:
            try:
                sw.req.release()
            except Exception:
                pass

    log_path = Path(args.log)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    ts = datetime.datetime.now().isoformat(timespec="seconds")

    if args.sweep:
        print(f"[{args.label}] sweep ant={ant}  gain={args.gain} dB  offset={args.offset:+.1f} MHz")
        hdr = f"  {'Freq MHz':>8}  {'Noise7M':>9}  {'Band7M':>9}  {'dBFS/Hz':>9}  {'Peak':>6}  {'ΔN_base':>8}  {'Range':>7}"
        print(hdr)
    for f_mhz, lo_mhz, m in results:
        row = {
            "time": ts,
            "label": args.label,
            "uri": uri,
            "freq_mhz": f_mhz,
            "lo_mhz": lo_mhz,
            "offset_mhz": args.offset,
            "gain_db": args.gain,
            "ant": ant,
            **m,
        }
        if e8_res is not None and f_mhz == freqs[0]:
            row["interferer"] = e8_res

        base = load_latest(log_path, args.baseline, f_mhz, args.gain, ant) if args.label != args.baseline else None
        ref = load_latest(log_path, args.ref, f_mhz, args.gain, ant) if args.label not in (args.baseline, args.ref) else None

        if base is not None:
            row["delta_noise_db"] = round(row["noise_band_dbfs"] - base["noise_band_dbfs"], 2)
            row["noise_range_factor"] = round(10.0 ** (-row["delta_noise_db"] / 20.0), 3)
        if ref is not None:
            row["delta_sig_db"] = round(row["sig_net_dbfs"] - ref["sig_net_dbfs"], 2)
            row["delta_snr_db"] = round(row["snr_db"] - ref["snr_db"], 2)
            loss_db = -row["delta_snr_db"]
            row["range_factor"] = round(10.0 ** (-loss_db / 20.0), 3)

        with open(log_path, "a") as fh:
            fh.write(json.dumps(row) + "\n")

        if args.sweep:
            dn_s = f"{row['delta_noise_db']:+7.2f}" if "delta_noise_db" in row else "     --"
            rf_s = f"{row['noise_range_factor']:6.3f}x" if "noise_range_factor" in row else "     --"
            warn = " CLIP!" if row["peak"] > 0.7 or row["clip"] > 0 else ""
            print(f"  {f_mhz:8.1f}  {row['noise_band_dbfs']:9.2f}  {row['sig_total_dbfs']:9.2f}  "
                  f"{row['noise_dbfs_hz']:9.2f}  {row['peak']:6.3f}  {dn_s:>8}  {rf_s:>7}{warn}")
        else:
            print(f"[{row['label']}] freq={f_mhz:.1f} MHz (LO {row['lo_mhz']:.1f})  ant={ant}  gain={args.gain} dB")
            print(f"  Noise ({row['sig_bw_mhz']:.1f} MHz): {row['noise_band_dbfs']:6.2f} dBFS  "
                  f"({row['noise_dbfs_hz']:6.2f} dBFS/Hz, spread {row['noise_spread_db']:.2f} dB)")
            print(f"  Victim band total: {row['sig_total_dbfs']:6.2f} dBFS  net: {row['sig_net_dbfs']:6.2f} dBFS  "
                  f"SNR: {row['snr_db']:6.2f} dB (spread {row['sig_spread_db']:.2f} dB)")
            print(f"  ADC peak: {row['peak']:.3f}  clip: {row['clip']:.5f}"
                  + ("  *** WARNING: NEAR/AT CLIPPING! ***" if row["peak"] > 0.7 or row["clip"] > 0 else ""))
            if "delta_noise_db" in row:
                print(f"  vs '{args.baseline}': ΔNoise = {row['delta_noise_db']:+.2f} dB")
            if "delta_snr_db" in row:
                pct = (1.0 - row["range_factor"]) * 100.0
                print(f"  vs '{args.ref}':  ΔSig = {row['delta_sig_db']:+.2f} dB  "
                      f"ΔSNR = {row['delta_snr_db']:+.2f} dB  →  Range = {row['range_factor']:.3f}× ({pct:+.1f}% drop)")
                if row["delta_sig_db"] < -1.0:
                    print("  *** LNA COMPRESSION DETECTED (victim signal dropped >1 dB) ***")

    if e8_res is not None:
        print(f"  Interferer ({e8_res['freq_mhz']:.1f} MHz, gain={e8_res['gain_db']} dB): "
              f"total={e8_res['sig_total_dbfs']:.2f} dBFS  peak={e8_res['peak']:.3f}"
              + ("  *** CLIPPING! ***" if e8_res["peak"] > 0.7 else ""))


if __name__ == "__main__":
    main()
