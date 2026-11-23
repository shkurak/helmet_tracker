#!/usr/bin/env python3
"""Loss and phase of one part, or the difference between two parts, from two chain_compare.py sweeps.

Every sweep measures the ratio RX2/RX1 = K * (parts on path 2) / (parts on path 1). K is everything left in place
(Pluto inputs, cables, splitter). Dividing two sweeps that differ in one change cancels K.

insert  --base: sweep without the part. --with: the same wiring with the part added to one path
        (--path 1 means the path to RX1). The result is the part's S21 relative to a direct connection:
        loss, phase and group delay. Reflections between the part and its neighbours change when it goes in,
        and the result includes that (expect up to ~0.5 dB / 3 deg ripple; see cable B-A in swap_solve_hk0.txt).
          python3 bench/part_solve.py insert --base "comp base" --with "comp BPFa@1" --path 1
swap    --a: part X on path 1 and Y on path 2. --b: X and Y swapped, nothing else touched.
        The result is Y - X with everything else cancelled. Halving the phase leaves a 180 deg ambiguity. The
        branch within +-90 deg at the band centre is taken and followed across frequency, because two parts of
        one type should differ by much less than 90 deg.
          python3 bench/part_solve.py swap --a "comp BPF ab" --b "comp BPF ba"
chain   --a: the finished chains on their own RX ports, chain 1 fed from splitter out1. --b: the same, with only
        the cable ends swapped at the splitter outputs. The result is K = chain 2 / chain 1 (everything from the
        cable end at the splitter to the samples), with the splitter cancelled. With the same signal on both
        cable ends, RX2 = K * RX1, so RX2 / K (or RX1 * K) equalises the channels. The splitter is solved first
        (its outputs differ by a few degrees, so the halving branch near 0 is safe) and then divided out; halving
        K itself would fail because K holds the ~170 deg between the Pluto inputs. --out writes K per frequency
        to a JSON file for the receiving software.
          python3 bench/part_solve.py chain --a "final M1" --b "final M2" --out cal/chain_cal.json
level   --run: a chain_compare.py --txgains run (HackRF level stepped at one frequency) with a limiter on path --path
        and a plain reference path, each behind a 20 dB attenuator. The reference's level stands for the limiter's
        input. The ratio limiter path / reference path, relative to the lowest steps, is the limiter's compression and
        phase change; the HackRF and LNA's own compression and the HackRF's step errors cancel in it. Printed: where
        the compression reaches 0.2-10 dB and the phase moves 1-10 deg, how much the output still rises over the top
        6 dB of input, the amp's gain (from the TX gains run both with and without it), how far the HackRF + LNA
        were compressed at the top, and the linearity check (top and a low step at lower RX gain). The limiter
        reflects what it stops, and the splitter's finite isolation lets a little of that into the reference path,
        so expect ~0.5 dB / few deg of extra wobble once it limits hard. --dbm0 (Pluto input in dBm that reads 0 dBFS
        at RX gain 0, an estimate) adds estimated dBm at the limiter, counting --pad dB between it and the RX port.
        --leak: the same run with the limiter path unscrewed at its input (chain_compare.py --open-path): per step,
        how far the radiation stays below the limiter's output, and the worst error it can cause in the ratio.
          python3 bench/part_solve.py level --run "lim A dotCable" --path 1 --leak "lim A leak"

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
p = sub.add_parser("level")
p.add_argument("--run", required=True, help="label prefix of a chain_compare.py --txgains run")
p.add_argument("--path", type=int, choices=(1, 2), required=True,
               help="the limiter sits on the path to RX1 or RX2; the other path is the reference")
p.add_argument("--base", type=int, default=5, help="number of lowest steps that set the small-signal ratio")
p.add_argument("--dbm0", type=float, help="estimated Pluto input (dBm) that reads 0 dBFS at RX gain 0")
p.add_argument("--pad", type=float, default=20, help="dB between each path and its RX port (for --dbm0)")
p.add_argument("--leak", help="label prefix of the same run with the limiter path open at its input (--open-path)")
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


def zrow(r):
    return 10 ** (r["diff_db"] / 20) * np.exp(1j * np.radians(r["phase_deg"]))


def level_mode():
    run = [r for r in rows if r.get("label", "").startswith(args.run) and "amp" in r]
    if not run:
        raise SystemExit(f"no level-mode rows with a label starting with {args.run!r} in {args.log}")
    gains = [r["gain"] for r in run]
    g0 = max(set(gains), key=gains.count)  # the run's RX gain; the linearity check used less
    steps = {}
    for r in run:  # latest row per step
        if r["gain"] == g0:
            steps[(r["txgain"], r["amp"])] = r
    bad = [k for k, r in steps.items() if not r.get("found", True) or r.get("unstable", False)]
    if bad:
        print(f"skipped {len(bad)} steps with no tone or unstable captures: {sorted(bad)}")
    ref_k, lim_k = ("rx2_dbfs", "rx1_dbfs") if args.path == 1 else ("rx1_dbfs", "rx2_dbfs")
    main = sorted((r for k, r in steps.items() if k not in bad), key=lambda r: r[ref_k])
    if len(main) < args.base + 2:
        raise SystemExit(f"only {len(main)} usable steps")
    sgn = -1 if args.path == 1 else 1  # limiter path / reference = (RX2/RX1)**sgn
    q = np.array([zrow(r) ** sgn for r in main])
    ref, lim = np.array([r[ref_k] for r in main]), np.array([r[lim_k] for r in main])
    nb = args.base
    qb = np.median(np.abs(q[:nb])) * np.exp(1j * np.angle(np.mean(q[:nb] / np.abs(q[:nb]))))
    comp = db(q / qb)
    dph = np.degrees(np.unwrap(np.angle(q / qb)))
    xin = ref - np.median(ref[:nb])  # input rise over the small-signal steps
    est = (lambda v: v - g0 + args.dbm0 + args.pad) if args.dbm0 is not None else None
    print(f"limiter on path {args.path}, reference path {3 - args.path}; run {args.run!r}, RX gain {g0}, "
          f"{run[0]['f_mhz']:g} MHz; sorted by the reference level")
    print("TXg amp | ref dBFS  lim dBFS | lim/ref dB    deg | noise dB deg" + (" | est dBm in   out" if est else ""))
    for j, r in enumerate(main):
        line = (f"{r['txgain']:3d} {'ON ' if r['amp'] else 'off'} | {ref[j]:8.2f} {lim[j]:8.2f} | {comp[j]:+8.2f} "
                f"{dph[j]:+7.1f} | {r['noise_db']:.3f} {r['noise_deg']:.2f}")
        print(line + (f" | {est(ref[j]):+6.1f} {est(lim[j]):+6.1f}" if est else ""))
    print()
    print(f"small signal: the lowest {nb} steps ({ref[0]:.1f} to {ref[nb - 1]:.1f} dBFS) agree within "
          f"{np.ptp(comp[:nb]):.2f} dB / {np.ptp(dph[:nb]):.1f} deg")

    # The source chain (HackRF + LNA, seen through the reference path): level against the HackRF setting.
    on = {r["txgain"]: r[ref_k] for r in main if r["amp"]}
    off = {r["txgain"]: r[ref_k] for r in main if not r["amp"]}
    both = sorted(set(on) & set(off))[:5]
    amp_db = float(np.median([on[g] - off[g] for g in both])) if both else (0.0 if not on else np.nan)
    if both:
        print(f"amp gain {amp_db:+.1f} dB (TX gains {both[0]}-{both[-1]}, run with and without it)")
    if np.isfinite(amp_db):
        lin = np.array([r["txgain"] + (amp_db if r["amp"] else 0) for r in main])
        o = np.argsort(lin)
        sc = (ref - lin)[o]
        sc -= np.median(sc[:nb])
        print(f"source chain (HackRF + LNA, through the reference path): {sc[-1]:+.1f} dB from linear at the top step, "
              f"the reference rose {ref.max() - ref.min():.1f} dB over a {lin.max() - lin.min():.1f} dB span of settings")

    def cross(y, level):
        """Interpolated index where y first reaches level (y falling or rising past it), or None."""
        hit = np.flatnonzero((y >= level) if level > 0 else (y <= level))
        if not len(hit) or hit[0] == 0:
            return None
        j = hit[0]
        return j - 1 + (level - y[j - 1]) / (y[j] - y[j - 1])

    def at(v, x):
        return float(np.interp(x, np.arange(len(v)), v))

    for c in (0.2, 0.5, 1, 3, 6, 10):
        x = cross(comp, -c)
        if x is None:
            print(f"compression {c:g} dB: not reached (at most {-comp.min():.2f} dB)")
            break
        txt = (f"compression {c:4g} dB at {at(xin, x):5.1f} dB above the small-signal steps (ref {at(ref, x):6.1f} dBFS), "
               f"output {at(lim, x):6.1f} dBFS, phase {at(dph, x):+6.1f} deg")
        print(txt + (f"; est. limiter in {est(at(ref, x)):+.1f} dBm, out {est(at(lim, x)):+.1f} dBm" if est else ""))
    for t in (1, 3, 10):
        x = cross(np.abs(dph), t)
        if x is None:
            print(f"phase change {t} deg: not reached (at most {np.abs(dph).max():.1f} deg)")
            break
        print(f"phase change {t:2d} deg at {at(xin, x):5.1f} dB above the small-signal steps (ref {at(ref, x):6.1f} dBFS), "
              f"compression {-at(comp, x):.2f} dB")
    top = xin >= xin.max() - 6
    if top.sum() >= 3 and np.ptp(ref[top]) >= 2:
        k = np.polyfit(ref[top], lim[top], 1)[0]
        print(f"top {np.ptp(ref[top]):.1f} dB of input: the output rises {k:.2f} dB per dB (1 = no limiting, 0 = flat)")
    j = int(np.argmax(lim))
    print(f"highest output {lim[j]:.1f} dBFS at ref {ref[j]:.1f} dBFS" + (f" (est. {est(lim[j]):+.1f} dBm at the limiter "
          f"output; the Pluto's limit is +2.5 dBm)" if est else ""))

    chk = [r for r in run if r["gain"] != g0 and r.get("found", True) and not r.get("unstable", False)]
    if chk:
        print(f"linearity check at RX gain {chk[0]['gain']} (vs {g0}):")
        dd = []
        for r in chk:
            m = steps.get((r["txgain"], r["amp"]))
            if m is None:
                continue
            d = zrow(r) / zrow(m)
            dd.append(d)
            print(f"  TX gain {r['txgain']} {'ON ' if r['amp'] else 'off'}: RX1 {r['rx1_dbfs'] - m['rx1_dbfs']:+.2f} dB, "
                  f"RX2 {r['rx2_dbfs'] - m['rx2_dbfs']:+.2f} dB, RX2/RX1 {db(d):+.2f} dB {deg(d):+.1f} deg")
        if len(dd) >= 2:
            e = dd[-2] / dd[-1]
            print(f"  top minus bottom: {db(e):+.2f} dB {deg(e):+.1f} deg (the Pluto is linear at the top if within "
                  f"~0.1 dB / 1 deg; otherwise the reference channel was compressing)")

    if args.leak:
        lrun = [r for r in rows if r.get("label", "").startswith(args.leak) and "amp" in r]
        if not lrun:
            raise SystemExit(f"no level-mode rows with a label starting with {args.leak!r} in {args.log}")
        lg = [r["gain"] for r in lrun]
        lk = {(r["txgain"], r["amp"]): r for r in lrun if r["gain"] == max(set(lg), key=lg.count)}
        snr_k, floor_k = ("rx1_snr", "rx1_floor") if args.path == 1 else ("rx2_snr", "rx2_floor")
        print(f"leak check {args.leak!r}: path {args.path} open at the limiter's input; margin = limiter output in the "
              f"main run minus what the open path still shows, both against the reference (the HackRF's drift cancels)")
        print("TXg amp | margin dB | worst error dB  deg")
        ms = []
        for r in main:
            L = lk.get((r["txgain"], r["amp"]))
            if L is None or not L.get("found", True):
                continue
            floor = L[snr_k] < 6  # the open path showed (next to) nothing: count it at 6 dB over its noise, a bound
            leak = L[floor_k] + 6 if floor and floor_k in L else L[lim_k]
            m = (r[lim_k] - r[ref_k]) - (leak - L[ref_k])
            a = 10 ** (-m / 20)
            ms.append((m, floor))
            print(f"{r['txgain']:3d} {'ON ' if r['amp'] else 'off'} | {'>=' if floor else '  '}{m:6.1f}  | "
                  f"{20 * np.log10(1 + a):10.3f} {np.degrees(np.arcsin(min(a, 1))):5.2f}")
        err = lambda m: (20 * np.log10(1 + 10 ** (-m / 20)), np.degrees(np.arcsin(min(10 ** (-m / 20), 1))))
        seen_m = [m for m, floor in ms if not floor]
        if seen_m:
            print(f"where the open path showed the tone ({len(seen_m)} steps): smallest margin {min(seen_m):.1f} dB, so "
                  f"the radiation moves the ratio by at most {err(min(seen_m))[0]:.3f} dB / {err(min(seen_m))[1]:.2f} deg")
        if len(seen_m) < len(ms):
            m = ms[-1][0]
            print(f"{len(ms) - len(seen_m)} steps showed nothing on the open path; there the margin is only bounded by the "
                  f"noise (at the top step >= {m:.1f} dB, at most {err(m)[0]:.3f} dB / {err(m)[1]:.2f} deg)")


if args.mode == "level":
    level_mode()
    raise SystemExit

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
