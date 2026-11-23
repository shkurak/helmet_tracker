#!/usr/bin/env python3
"""Split the RX2-RX1 difference into splitter outputs, cables and Pluto inputs, from four chain_compare.py sweeps.

Each sweep measures RX2-RX1 = S + C + R with signs that depend on where things are plugged:
  S = splitter out2 - out1, C = cable B - cable A, R = Pluto RX2 input - RX1 input (gain and phase).
Going from one layout to the next, only one end of the cables is swapped:

  M1  out1-A-RX1  out2-B-RX2    =  S + C + R    (start)
  M2  out2-A-RX1  out1-B-RX2    = -S + C + R    (swap at the splitter)
  M3  out1-B-RX1  out2-A-RX2    =  S - C + R    (then swap at the Pluto)
  M4  out2-B-RX1  out1-A-RX2    = -S - C + R    (then swap at the splitter again)

S = (M1-M2)/2, C = (M1-M3)/2, R = M1-S-C. M4 is a check: M1+M4-M2-M3 should be 0. What is left there is
reconnection scatter plus reflections between parts that don't add up the simple way.
Halving a phase leaves a 180 degree ambiguity. It is resolved by assuming S and C behave like a pure delay
(phase through 0 at 0 Hz), and the slope gives the delay difference.

  python3 bench/swap_solve.py --m1 "hk M1" --m2 "hk M2" --m3 "hk M3" --m4 "hk M4"
"""
import argparse
import json

import numpy as np

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--log", default="logs/chain_compare.jsonl")
for k in (1, 2, 3, 4):
    ap.add_argument(f"--m{k}", required=k < 4, help=f"label prefix of layout M{k} (latest row per frequency is used)")
args = ap.parse_args()

rows = [json.loads(line) for line in open(args.log) if line.strip()]


def layout(prefix):
    """{f_mhz: complex RX2/RX1 ratio}, latest row per frequency among rows whose label starts with prefix."""
    out = {}
    for r in rows:
        if r.get("label", "").startswith(prefix):
            out[r["f_mhz"]] = 10 ** (r["diff_db"] / 20) * np.exp(1j * np.radians(r["phase_deg"]))
    if not out:
        raise SystemExit(f"no rows with a label starting with {prefix!r} in {args.log}")
    return out


M = {k: layout(getattr(args, f"m{k}")) for k in (1, 2, 3, 4) if getattr(args, f"m{k}")}
F = np.array(sorted(set.intersection(*(set(m) for m in M.values()))))
if len(F) == 0:
    raise SystemExit("the layouts share no frequencies")
m = {k: np.array([v[f] for f in F]) for k, v in M.items()}


def half(r):
    """Square root of the ratio r across frequency, on the branch that extrapolates to 0 degrees at 0 Hz."""
    ph = np.unwrap(np.angle(r))
    if len(F) > 2:
        b = np.polyfit(F, ph, 1)[1]
        ph -= 2 * np.pi * np.round(b / (2 * np.pi))  # unwrap may start on any 2 pi multiple
    h = np.sqrt(np.abs(r)) * np.exp(1j * ph / 2)
    return h


def delay_ps(r):
    """Delay difference implied by the phase slope of r (positive = the second path is longer) and its 1-sigma error.
    Over a 500 MHz sweep 10 ps is only 1.8 degrees of slope, so ripple of a few degrees makes small delays meaningless."""
    if len(F) < 4:
        return float("nan"), float("nan")
    k, cov = np.polyfit(F * 1e6, np.unwrap(np.angle(r)), 1, cov=True)
    return float(-k[0] / (2 * np.pi) * 1e12), float(np.sqrt(cov[0, 0]) / (2 * np.pi) * 1e12)


S = half(m[1] / m[2])
C = half(m[1] / m[3])
R = m[1] / S / C
db = lambda z: 20 * np.log10(np.abs(z))
deg = lambda z: np.degrees(np.angle(z))

head = "  F MHz | splitter out2-out1 | cable B-A        | Pluto RX2-RX1    "
if 4 in m:
    Z = m[1] * m[4] / m[2] / m[3]
    head += "| check M1+M4-M2-M3"
print(head)
for j, f in enumerate(F):
    line = (f"{f:7.1f} | {db(S[j]):+6.2f} dB {deg(S[j]):+6.1f} | {db(C[j]):+6.2f} dB {deg(C[j]):+6.1f} | "
            f"{db(R[j]):+6.2f} dB {deg(R[j]):+6.1f} ")
    if 4 in m:
        line += f"| {db(Z[j]):+6.2f} dB {deg(Z[j]):+6.1f}"
    print(line)
print()
for name, z in (("splitter out2-out1", S), ("cable B-A", C), ("Pluto RX2-RX1", R)):
    ph = np.degrees(np.unwrap(np.angle(z)))
    print(f"{name:19s} level {np.median(db(z)):+.2f} dB (range {db(z).min():+.2f} to {db(z).max():+.2f}), "
          f"phase {deg(np.mean(z / np.abs(z))):+.1f} deg (range over band {np.ptp(ph):.1f}), "
          "delay {:+.1f} +- {:.1f} ps".format(*delay_ps(z)))
if 4 in m:
    print(f"check M1+M4-M2-M3   level max |{np.abs(db(Z)).max():.2f}| dB, phase max |{np.abs(deg(Z)).max():.1f}| deg")
print("1 ps of delay is about 0.2 mm of PTFE cable; at 5.8 GHz 1 mm of such cable is about 10 degrees.")
