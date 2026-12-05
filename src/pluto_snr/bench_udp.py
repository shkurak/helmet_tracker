#!/usr/bin/env python3
"""UDP benchmark client & offline accuracy verifier for pluto_snr."""
import argparse
import json
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
import df_live  # noqa: E402
import head_app  # noqa: E402

PSNR_MAGIC = 0x50534E52
CMD_FPV = 1
CMD_MAVIC = 2
CMD_PING = 3
CMD_SET_ONLY = 4

REQ_FMT = "<IIBBHQiI"   # 28 bytes
REP_FMT = "<IIBBhffffIIfff"  # 48 bytes
assert struct.calcsize(REQ_FMT) == 28
assert struct.calcsize(REP_FMT) == 48


def pack_req(seq, cmd, ant_id=0, nfft=0, freq_hz=0, gain_db=-1, n_samples=0):
    return struct.pack(REQ_FMT, PSNR_MAGIC, seq, cmd, ant_id, nfft, freq_hz, gain_db, n_samples)


def unpack_rep(data):
    fields = struct.unpack(REP_FMT, data[:48])
    return dict(
        magic=fields[0], seq=fields[1], cmd=fields[2], ant_id=fields[3], status=fields[4],
        band_db=fields[5], noise_db=fields[6], snr_db=fields[7], peak=fields[8],
        cap_us=fields[9], dsp_us=fields[10], contrast=fields[11], cfo_hz=fields[12], cp_p1=fields[13],
    )


def run_udp_bench(host, port, iters, fc_mhz, gain_db, nfft, pipelined):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(5.0)
    addr = (host, port)

    # Ping check
    t0 = time.monotonic()
    sock.sendto(pack_req(1, CMD_PING), addr)
    rep = unpack_rep(sock.recv(128))
    ping_ms = (time.monotonic() - t0) * 1e3
    assert rep["magic"] == PSNR_MAGIC and rep["status"] == 0, f"bad ping: {rep}"
    print(f"# Connected to {host}:{port}, ping={ping_ms:.3f} ms, mode={'pipelined' if pipelined else 'sequential'}")

    # Set initial LO/gain
    sock.sendto(pack_req(2, CMD_SET_ONLY, freq_hz=int(round(fc_mhz * 1e6)), gain_db=gain_db), addr)
    rep = unpack_rep(sock.recv(128))
    assert rep["status"] == 0, f"set failed: {rep}"

    cases = [
        ("fpv",   CMD_FPV,   1, nfft),
        ("fpv",   CMD_FPV,   2, nfft),
        ("fpv",   CMD_FPV,   3, nfft),
        ("fpv",   CMD_FPV,   6, nfft),
        ("mavic", CMD_MAVIC, 12, 0),
    ]
    print(f"{'mode':8s} {'ms':>4s} {'nfft':>5s} {'rtt_med':>8s} {'rtt_p90':>8s} {'rtt_max':>8s} "
          f"{'cap_med':>8s} {'dsp_med':>8s} {'wall/c':>8s} {'rate_Hz':>8s}")

    seq = 100
    for name, cmd, dur_ms, nf in cases:
        ns = dur_ms * 20000
        # Warmup (buffer resize + 2 captures)
        for _ in range(3):
            seq += 1
            sock.sendto(pack_req(seq, cmd, ant_id=0, nfft=nf, n_samples=ns), addr)
            unpack_rep(sock.recv(128))

        rtts, caps, dsps = [], [], []
        if not pipelined:
            t_wall0 = time.monotonic()
            for i in range(iters):
                seq += 1
                t0 = time.monotonic()
                sock.sendto(pack_req(seq, cmd, ant_id=i & 1, nfft=nf, n_samples=ns), addr)
                rep = unpack_rep(sock.recv(128))
                t1 = time.monotonic()
                assert rep["status"] == 0 and rep["seq"] == seq
                rtts.append((t1 - t0) * 1e3)
                caps.append(rep["cap_us"] / 1e3)
                dsps.append(rep["dsp_us"] / 1e3)
            wall_ms = (time.monotonic() - t_wall0) * 1e3 / iters
        else:
            # 2-in-flight pipelining (keeps Core 0 DMA and Core 1 DSP overlapped)
            t_wall0 = time.monotonic()
            inflight = {}
            sent = 0
            recvd = 0
            while recvd < iters:
                while sent < iters and len(inflight) < 2:
                    seq += 1
                    inflight[seq] = time.monotonic()
                    sock.sendto(pack_req(seq, cmd, ant_id=sent & 1, nfft=nf, n_samples=ns), addr)
                    sent += 1
                rep = unpack_rep(sock.recv(128))
                t1 = time.monotonic()
                assert rep["status"] == 0 and rep["seq"] in inflight
                t0 = inflight.pop(rep["seq"])
                rtts.append((t1 - t0) * 1e3)
                caps.append(rep["cap_us"] / 1e3)
                dsps.append(rep["dsp_us"] / 1e3)
                recvd += 1
            wall_ms = (time.monotonic() - t_wall0) * 1e3 / iters

        print(f"{name:8s} {dur_ms:4d} {nf:5d} "
              f"{np.median(rtts):8.3f} {np.percentile(rtts, 90):8.3f} {np.max(rtts):8.3f} "
              f"{np.median(caps):8.3f} {np.median(dsps):8.3f} {wall_ms:8.3f} {1000.0 / wall_ms:8.1f}")
    sock.close()


def run_verify(binary, ssh_prefix=None, nffts=(512, 256, 4096)):
    def call_bin(raw_bytes, args_list):
        cmd = (ssh_prefix.split() if ssh_prefix else []) + [binary] + args_list
        p = subprocess.run(cmd, input=raw_bytes, capture_output=True, check=True)
        return json.loads(p.stdout.decode().strip())

    # 1. FPV reference: captures/false_fpv_2026-11-25/a8_ref/raw_first4.npz
    npz_path = ROOT / "captures/false_fpv_2026-11-25/a8_ref/raw_first4.npz"
    z = np.load(npz_path)
    keys = sorted(z.keys())
    print(f"=== FPV Accuracy vs df_live.band_pn (4096-pt) on {npz_path.name} ({len(keys)} captures) ===")

    ref = {}
    for k in keys:
        arr = z[k]
        d = arr.astype(np.float32) / 2048.0
        x = d[:, 0] + 1j * d[:, 1]
        p, n = df_live.band_pn(x, 20e6)
        ref[k] = dict(p=p, n=n, band_db=df_live.db(p), noise_db=df_live.db(n),
                      snr_db=df_live.db(p / n), peak=head_app.peak(x))

    # Pair keys (a0 vs a1 for each p0..p3)
    pairs = sorted({k[:-3] for k in keys})

    for nf in nffts:
        res = {}
        snr_diffs = []
        peak_diffs = []
        ddb_diffs = []
        for k in keys:
            raw = np.ascontiguousarray(z[k], dtype=np.int16).tobytes()
            r = call_bin(raw, ["--test-raw", "-", "--mode", "fpv", "--nfft", str(nf)])
            res[k] = r
            snr_diffs.append(r["snr_db"] - ref[k]["snr_db"])
            peak_diffs.append(abs(r["peak"] - ref[k]["peak"]))

        for base in pairs:
            k0, k1 = f"{base}_a0", f"{base}_a1"
            ref_ddb = df_live.band_pair((ref[k0]["p"], ref[k0]["n"]), (ref[k1]["p"], ref[k1]["n"]))["ddb"]
            p0, n0 = 10.0 ** (res[k0]["band_db"] / 10.0), 10.0 ** (res[k0]["noise_db"] / 10.0)
            p1, n1 = 10.0 ** (res[k1]["band_db"] / 10.0), 10.0 ** (res[k1]["noise_db"] / 10.0)
            c_ddb = df_live.band_pair((p0, n0), (p1, n1))["ddb"]
            ddb_diffs.append(c_ddb - ref_ddb)

        print(f"  nfft={nf:4d}: max|dSNR|={max(abs(x) for x in snr_diffs):.4f} dB "
              f"(mean {np.mean(snr_diffs):+.4f}), max|dDDB|={max(abs(x) for x in ddb_diffs):.4f} dB, "
              f"max|dPeak|={max(peak_diffs):.6f}")

    # 2. Mavic CP reference: captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8
    cs8_path = ROOT / "captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8"
    if cs8_path.exists():
        print(f"\n=== Mavic O3 CP Accuracy vs df_live.measure_cp on {cs8_path.name} (3 x 12 ms) ===")
        raw_all = np.fromfile(cs8_path, dtype=np.int8, count=240000 * 2 * 3)
        for seg_i in range(3):
            seg = raw_all[seg_i * 480000:(seg_i + 1) * 480000]
            d = seg.reshape(-1, 2).astype(np.float32) / 128.0
            x = d[:, 0] + 1j * d[:, 1]
            ref_cp = df_live.measure_cp(x, x, 20e6)
            c_cp = call_bin(seg.tobytes(), ["--test-raw", "-", "--mode", "mavic", "--cs8", "--nsamp", "240000"])
            print(f"  seg {seg_i}: contrast ref={ref_cp['contrast']:.3f} c={c_cp['contrast']:.3f} (diff {c_cp['contrast']-ref_cp['contrast']:+.4f}) | "
                  f"p1 ref={ref_cp['p1']:.3f} c={c_cp['cp_p1']:.3f} (diff {c_cp['cp_p1']-ref_cp['p1']:+.4f} dB) | "
                  f"cfo ref={ref_cp['cfo_hz']:.1f} c={c_cp['cfo_hz']:.1f} Hz")


def run_client_bench(host, port, fc_mhz, gain_db, nfft):
    """Benchmark PlutoSnrClient (CMD_FLAG_DMA_ACK pipelined batches + 18-step CMD_SPEC 5.8 GHz sweep)."""
    sys.path.insert(0, str(ROOT / "src"))
    import band_scan as bs
    from pluto_snr.client import CMD_FPV, CMD_FPV_OFF, CMD_MAVIC, PlutoSnrClient, PlutoSnrScanRx

    cli = PlutoSnrClient(host, port, timeout=2.0)
    try:
        rtt = cli.ping()
        print(f"=== PlutoSnrClient live bench ({host}:{port}, ping {rtt:.2f} ms, nfft={nfft}) ===")

        # 1. Pipelined DMA_DONE lock bursts (simulated GPIO switch callback)
        cases = [
            ("fpv_off_3ant_1ms_x3", ["az0", "c", "az1"] * 3,       CMD_FPV_OFF, 20000, 30),
            ("fpv_off_4ant_1ms_x3", ["az0", "c", "az1", "el"] * 3, CMD_FPV_OFF, 20000, 25),
            ("fpv_4ant_1ms_x2",     ["az0", "c", "az1", "el"] * 2, CMD_FPV,     20000, 30),
            ("mav_4ant_12ms",       ["az0", "c", "az1", "el"],     CMD_MAVIC,  240000, 10),
        ]
        print(f"{'burst':<20} {'caps':>4} {'med_ms':>8} {'p90_ms':>8} {'upd_Hz':>8} {'cap_ms':>8} {'dsp_ms':>8}")
        for name, ants, cmd, ns, iters in cases:
            tune_fc = fc_mhz + 4.0 if cmd == CMD_FPV_OFF else fc_mhz
            cli.capture_batch(ants, lambda _: None, cmd, fc_mhz=tune_fc, gain_db=gain_db, n_samples=ns, nfft=nfft, pipelined=True)
            wall_ms, cap_us, dsp_us = [], [], []
            for _ in range(iters):
                t0 = time.monotonic()
                reps = cli.capture_batch(ants, lambda _: None, cmd, fc_mhz=tune_fc, gain_db=gain_db, n_samples=ns, nfft=nfft, pipelined=True)
                wall_ms.append((time.monotonic() - t0) * 1e3)
                cap_us.extend(r["cap_us"] for r in reps)
                dsp_us.extend(r["dsp_us"] for r in reps)
            med = float(np.median(wall_ms))
            p90 = float(np.percentile(wall_ms, 90))
            print(f"{name:<20} {len(ants):>4} {med:>8.2f} {p90:>8.2f} {1000.0/med:>8.1f} "
                  f"{np.median(cap_us)/1e3:>8.2f} {np.median(dsp_us)/1e3:>8.2f}")

        # 2. Full 18-step 5.8 GHz blind band sweep via CMD_SPEC (2-ant and 3-ant)
        steps = 5640 + 8 + 16 * np.arange(18)
        bins = bs.Bins(8.0)
        for sw_ants in (("az0", "az1"), ("az0", "az1", "c")):
            srx = PlutoSnrScanRx(cli, ants=None, n_sweep=240000, nfft_sweep=nfft, sweep_ants=sw_ants, gain=gain_db)
            srx.sweep_step(float(steps[0]), bins)  # warmup
            ts = []
            for _ in range(3):
                t0 = time.monotonic()
                f, s, floor, e1, e, P = bs.sweep(srx, steps, bins)
                ts.append(time.monotonic() - t0)
            print(f"band_sweep_18x{len(sw_ants)}ant (CMD_SPEC 12 ms, nfft={nfft}): "
                  f"med {np.median(ts):.2f} s ({[round(v, 2) for v in ts]}), P.shape={P.shape}")
    finally:
        cli.close()


def main():
    ap = argparse.ArgumentParser(description="pluto_snr UDP benchmark & offline accuracy verifier")
    ap.add_argument("--host", default="192.168.2.1")
    ap.add_argument("--port", type=int, default=5800)
    ap.add_argument("--iters", type=int, default=100)
    ap.add_argument("--fc", type=float, default=5806.0)
    ap.add_argument("--gain", type=int, default=50)
    ap.add_argument("--nfft", type=int, default=512)
    ap.add_argument("--pipe", action="store_true", help="2-in-flight pipelined UDP requests")
    ap.add_argument("--client-bench", action="store_true", help="Benchmark PlutoSnrClient DMA_ACK bursts + 18-step CMD_SPEC sweep")
    ap.add_argument("--verify", metavar="BINARY", help="Run offline accuracy verification against df_live.py")
    ap.add_argument("--ssh", help="Optional SSH prefix to run --verify binary remotely (e.g. on Pluto)")
    args = ap.parse_args()

    if args.verify:
        run_verify(args.verify, ssh_prefix=args.ssh)
    elif args.client_bench:
        run_client_bench(args.host, args.port, args.fc, args.gain, args.nfft)
    else:
        run_udp_bench(args.host, args.port, args.iters, args.fc, args.gain, args.nfft, args.pipe)


if __name__ == "__main__":
    main()
