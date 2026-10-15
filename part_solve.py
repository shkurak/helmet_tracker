#!/usr/bin/env python3
"""Loss and phase of one part, or the difference between two parts, from two chain_compare.py sweeps.

Every sweep measures the ratio RX2/RX1 = K * (parts on path 2) / (parts on path 1). K is everything left in place
(Pluto inputs, cables, splitter). Dividing two sweeps that differ in one change cancels K.

insert  --base: sweep without the part. --with: the same wiring with the part added to one path
        (--path 1 means the path to RX1). The result is the part's S21 relative to a direct connection:
        loss, phase and group delay. Reflections between the part and its neighbours change when it goes in,
        and the result includes that (expect up to ~0.5 dB / 3 deg ripple; see cable B-A in swap_solve_hk0.txt).
          python3 part_solve.py insert --base "comp base" --with "comp BPFa@1" --path 1
swap    --a: part X on path 1 and Y on path 2. --b: X and Y swapped, nothing else touched.
        The result is Y - X with everything else cancelled. Halving the phase leaves a 180 deg ambiguity. The
        branch within +-90 deg at the band centre is taken and followed across frequency, because two parts of
        one type should differ by much less than 90 deg.
          python3 part_solve.py swap --a "comp BPF ab" --b "comp BPF ba"
chain   --a: the finished chains on their own RX ports, chain 1 fed from splitter out1. --b: the same, with only
        the cable ends swapped at the splitter outputs. The result is K = chain 2 / chain 1 (everything from the
        cable end at the splitter to the samples), with the splitter cancelled. With the same signal on both
        cable ends, RX2 = K * RX1, so RX2 / K (or RX1 * K) equalises the channels. The splitter is solved first
        (its outputs differ by a few degrees, so the halving branch near 0 is safe) and then divided out; halving
        K itself would fail because K holds the ~170 deg between the Pluto inputs. --out writes K per frequency
        to a JSON file for the receiving software.
          python3 part_solve.py chain --a "final M1" --b "final M2" --out cal/chain_cal.json

Where a part stops more than --max-loss dB, its path is close to the pickup floor (~55 dB below the cabled
level on this bench) and those rows are marked "?".
"""
import argparse
import json

import numpy as np

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--log", default="logs/chain_compare.jsonl")
ap.add_argument("--band", default="5810:5830", help="MHz range for the operating-band summary (Mavic 5819.5)")
ap.add_argument("--max-loss", type=float, default=20, help="dB; rows where a path loses more are marked '?'")
sub = ap.add_subparsers(dest="mode", required=True)
p = sub.add_parser("insert")
p.add_argument("--base", required=True, help="label prefix of the sweep without the part")
p.add_argument("--with", dest="withp", required=True, help="label prefix of the sweep with the part")
p.add_argument("--path", type=int, choices=(1, 2), required=True, help="the part sits on the path to RX1 or RX2")
p = sub.add_parser("swap")
p.add_argument("--a", required=True, help="label prefix: X on path 1, Y on path 2")
p.add_argument("--b", required=True, help="label prefix: X and Y swapped")
p = sub.add_parser("chain")
p.add_argument("--a", required=True, help="label prefix: chain 1 from out1 to RX1, chain 2 from out2 to RX2")
p.add_argument("--b", required=True, help="label prefix: the same chains, cable ends swapped at the splitter")
p.add_argument("--out", help="JSON file for the correction K per frequency")
args = ap.parse_args()

rows = [json.loads(line) for line in open(args.log) if line.strip()]


def layout(prefix):
    """{f_mhz: (complex RX2/RX1, rx1_dbfs, rx2_dbfs)}, latest row per frequency among labels starting with prefix."""
    out, skipped = {}, []
    for r in rows:
        if r.get("label", "").startswith(prefix):
            if not r.get("found", True) or r.get("unstable", False):
                skipped.append(r["f_mhz"])
                continue
            z = 10 ** (r["diff_db"] / 20) * np.exp(1j * np.radians(r["phase_deg"]))
            out[r["f_mhz"]] = (z, r["rx1_dbfs"], r["rx2_dbfs"])
    skipped = sorted(set(skipped) - set(out))  # a later good row at the same frequency wins
    if skipped:
        print(f"{prefix!r}: skipped {len(skipped)} rows with no tone or unstable captures: {skipped}")
    if not out:
        raise SystemExit(f"no rows with a label starting with {prefix!r} in {args.log}")
    return out


db = lambda z: 20 * np.log10(np.abs(z))
deg = lambda z: np.degrees(np.angle(z))
lo, hi = (float(x) for x in args.band.split(":"))

if args.mode == "insert":
    A, B = layout(args.base), layout(args.withp)
else:
    A, B = layout(args.a), layout(args.b)
F = np.array(sorted(set(A) & set(B)))
if len(F) == 0:
    raise SystemExit("the two sweeps share no frequencies")
ra = np.array([A[f][0] for f in F])
rb = np.array([B[f][0] for f in F])
i0 = int(np.argmin(np.abs(F - (lo + hi) / 2)))  # band centre, where phase branches are fixed


def unwrap_from(z, i):
    """Unwrapped phase of z in radians, shifted so that it equals the principal value at index i."""
    ph = np.unwrap(np.angle(z))
    return ph - 2 * np.pi * np.round((ph[i] - np.angle(z[i])) / (2 * np.pi))


if args.mode == "insert":
    D = ra / rb if args.path == 1 else rb / ra
    # Loss of the part = drop of the path's own level, read from the ratio (the HackRF level wanders between runs).
    loss = -db(D)
    ph = unwrap_from(D, i0)
    tau = -np.gradient(ph, 2 * np.pi * F * 1e6) * 1e12 if len(F) > 1 else np.full(len(F), np.nan)
    bad = loss > args.max_loss
    print(f"part on path {args.path}: S21 relative to a direct connection (base {args.base!r}, with {args.withp!r})")
    print("  F MHz |  S21 dB  phase deg | group delay ps")
    for j, f in enumerate(F):
        print(f"{f:7.1f} | {db(D[j]):+7.2f}  {deg(D[j]):+7.1f}  | {tau[j]:8.0f} {'?' if bad[j] else ''}")
    ok = ~bad
    sel = ok & (F >= lo) & (F <= hi)
    print()
    if ok.any():
        print(f"usable rows (loss <= {args.max_loss:g} dB): {F[ok].min():.0f}-{F[ok].max():.0f} MHz, "
              f"{ok.sum()} of {len(F)}; S21 from {db(D[ok]).min():+.2f} to {db(D[ok]).max():+.2f} dB")
    if (db(D) > 0.2).any():
        print(f"WARNING: S21 above 0 dB at {(db(D) > 0.2).sum()} frequencies. A passive part cannot have gain, so"
              " reflections between the part and its neighbours (or coupling into the other path) dominate here;"
              " these are not the part's own numbers.")
    if sel.any():
        print(f"band {lo:g}-{hi:g} MHz: S21 {np.median(db(D[sel])):+.2f} dB, phase {deg(np.mean(D[sel] / np.abs(D[sel]))):+.1f} deg, "
              f"group delay {np.median(tau[sel]):.0f} ps")
    print("Group delay includes the adapter (~0.1 ns for an SMA male-male). Phase is the part's electrical length mod 360.")
elif args.mode == "swap":
    r = ra / rb  # (Y/X)^2
    ph = unwrap_from(r, i0) / 2
    D = np.sqrt(np.abs(r)) * np.exp(1j * ph)
    # A stopband on either path puts that row near the pickup floor; judge by the weaker path in either sweep.
    floor = np.array([min(A[f][1], A[f][2], B[f][1], B[f][2]) for f in F])
    bad = floor < np.max(floor) - args.max_loss
    print(f"Y - X, where X sat on path 1 (RX1) and Y on path 2 (RX2) in {args.a!r}")
    print("  F MHz |  Y-X dB  phase deg | weakest path dBFS")
    for j, f in enumerate(F):
        print(f"{f:7.1f} | {db(D[j]):+7.2f}  {np.degrees(ph[j]):+7.1f}  | {floor[j]:+6.1f} {'?' if bad[j] else ''}")
    ok = ~bad
    sel = ok & (F >= lo) & (F <= hi)
    print()
    if ok.any():
        d, p = db(D[ok]), np.degrees(ph[ok])
        print(f"usable rows: {F[ok].min():.0f}-{F[ok].max():.0f} MHz, {ok.sum()} of {len(F)}; "
              f"level {np.median(d):+.2f} dB (range {d.min():+.2f} to {d.max():+.2f}), "
              f"phase {np.median(p):+.1f} deg (range {p.min():+.1f} to {p.max():+.1f})")
        if ok.sum() >= 4:
            k, cov = np.polyfit(F[ok] * 1e6, ph[ok], 1, cov=True)
            print(f"delay Y-X {-k[0] / (2 * np.pi) * 1e12:+.1f} +- {np.sqrt(cov[0, 0]) / (2 * np.pi) * 1e12:.1f} ps")
    if sel.any():
        print(f"band {lo:g}-{hi:g} MHz: Y-X {np.median(db(D[sel])):+.2f} dB, {np.median(np.degrees(ph[sel])):+.1f} deg")
else:
    r = ra / rb  # (splitter out2 / out1)^2; both chains cancel
    S = np.sqrt(np.abs(r)) * np.exp(1j * unwrap_from(r, i0) / 2)
    K = ra / S
    kph = unwrap_from(K, i0)
    print(f"chain 2 / chain 1 with the splitter cancelled ({args.a!r}, cable ends swapped at the splitter in {args.b!r})")
    print("  F MHz |  K dB   K deg  | splitter out2-out1 dB  deg")
    for j, f in enumerate(F):
        print(f"{f:7.1f} | {db(K[j]):+6.2f} {np.degrees(kph[j]):+7.1f} | {db(S[j]):+6.2f} {np.degrees(np.angle(S[j])):+6.1f}")
    print()
    k, sp = np.degrees(kph), np.degrees(np.angle(S))
    print(f"K over {F.min():.0f}-{F.max():.0f} MHz: {db(K).min():+.2f} to {db(K).max():+.2f} dB, {k.min():+.1f} to {k.max():+.1f} deg; "
          f"splitter {db(S).min():+.2f} to {db(S).max():+.2f} dB, {sp.min():+.1f} to {sp.max():+.1f} deg")
    sel = (F >= lo) & (F <= hi)
    if sel.any():
        print(f"band {lo:g}-{hi:g} MHz: K {np.median(db(K[sel])):+.2f} dB ({db(K[sel]).min():+.2f} to {db(K[sel]).max():+.2f}), "
              f"{deg(np.mean(K[sel] / np.abs(K[sel]))):+.1f} deg ({k[sel].min():+.1f} to {k[sel].max():+.1f})")
    if args.out:
        a_rows = [r for r in rows if r.get("label", "").startswith(args.a)]
        out = {
            "what": "K = chain 2 / chain 1 (RX2 relative to RX1) from the cable ends at the splitter to the samples. "
                    "Same signal on both cable ends gives RX2 = K * RX1; divide RX2 by K (or multiply RX1 by K) to equalise. "
                    "Interpolate K in level and unwrapped phase between the listed frequencies.",
            "labels": [args.a, args.b], "measured": a_rows[-1]["time"], "rx_gain_db": a_rows[-1]["gain"],
            "f_mhz": F.tolist(), "k_db": np.round(db(K), 3).tolist(), "k_deg": np.round(k, 2).tolist(),
            "splitter_db": np.round(db(S), 3).tolist(), "splitter_deg": np.round(sp, 2).tolist(),
        }
        with open(args.out, "w") as fh:
            json.dump(out, fh, indent=1)
        print(f"wrote {args.out}")
