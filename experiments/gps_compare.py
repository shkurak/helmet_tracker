#!/usr/bin/env python3
"""Measured bearing (df_live log) against the GPS bearing of the phone TX (app session gps.csv).

GPS bearing = azimuth from the stand to the phone minus the azimuth of the stand's 0 deg, wrapped to +-180 and
positive to the right (clockwise), like df_live. A reading covers the ~4 s before its timestamp, so the GPS track is
interpolated at its middle. GPS is off by 4-5 m near the stand: only readings at --min-dist or more are summarised.
Stops (the phone still for a while) give the cleanest pairs: they are listed separately.

  python3 experiments/gps_compare.py "field 2, GPS walk 3" experiments/field2_2026-10-24/phone/20261024_152623 \\
      --stand 49.339826 28.403242 --heading 286.5
"""
import argparse
import csv
import datetime
import json
import math
from pathlib import Path

import numpy as np

R = 6371000


def wrap(a):
    return (a + 180) % 360 - 180


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("label", help="df_live log label of the walk")
    ap.add_argument("sessions", nargs="+", help="phone session folders (gps.csv inside)")
    ap.add_argument("--stand", type=float, nargs=2, required=True, metavar=("LAT", "LON"))
    ap.add_argument("--heading", type=float, required=True, help="azimuth of the stand's 0 deg")
    ap.add_argument("--log", default="logs/df_live.jsonl")
    ap.add_argument("--span", type=float, default=4.0, help="time one reading covers, s")
    ap.add_argument("--min-dist", type=float, default=25, help="summarise readings at least this far, m")
    ap.add_argument("--stop-speed", type=float, default=0.3, help="GPS speed below this counts as standing, m/s")
    args = ap.parse_args()

    lat0, lon0 = args.stand
    g = [r for s in args.sessions for r in csv.DictReader(open(Path(s) / "gps.csv"))]
    g.sort(key=lambda r: int(r["t_ms"]))
    gt = np.array([int(r["t_ms"]) / 1000 for r in g])
    ge = np.array([math.radians(float(r["lon"]) - lon0) * R * math.cos(math.radians(lat0)) for r in g])
    gn = np.array([math.radians(float(r["lat"]) - lat0) * R for r in g])
    gacc = np.array([float(r["acc_m"]) for r in g])
    gspd = np.array([float(r["speed_mps"]) for r in g])

    rows = []
    for line in open(args.log):
        r = json.loads(line)
        if r.get("label") != args.label or not r.get("ok"):
            continue
        t1 = datetime.datetime.fromisoformat(r["time"]).timestamp()
        t = t1 - args.span / 2
        if not gt[0] <= t <= gt[-1]:
            continue
        e, n = np.interp(t, gt, ge), np.interp(t, gt, gn)
        win = (gt >= t1 - args.span) & (gt <= t1)
        spd = float(gspd[win].max()) if win.any() else float("nan")
        d = math.hypot(e, n)
        ga = wrap(math.degrees(math.atan2(e, n)) - args.heading)
        rows.append(dict(time=r["time"][11:19], dist=d, gps=ga, meas=r["angle"], side=r["side"], weak=r["weak"],
                         snr=min(r["snr1"], r["snr2"]), acc=float(np.interp(t, gt, gacc)), spd=spd,
                         gps_err=math.degrees(float(np.interp(t, gt, gacc)) / max(d, 1))))

    print(" time      dist   GPS ang  measured   diff   acc  ±deg  speed  SNRmin")
    for x in rows:
        m = f"{x['meas']:+7.1f}  {x['meas'] - x['gps']:+6.1f}" if x["meas"] is not None else f"  {x['side'] or '--'} out      "
        print(f" {x['time']} {x['dist']:5.1f} {x['gps']:+8.1f} {m} {x['acc']:5.1f} {x['gps_err']:5.1f} {x['spd']:5.2f} {x['snr']:6.1f}"
              + ("  stop" if x["spd"] < args.stop_speed else ""))

    far = [x for x in rows if x["dist"] >= args.min_dist and x["meas"] is not None]
    for name, sel in (("all readings", far), ("stops only", [x for x in far if x["spd"] < args.stop_speed])):
        if not sel:
            continue
        dd = np.array([x["meas"] - x["gps"] for x in sel])
        print(f"\n{name} >= {args.min_dist:g} m: {len(sel)}, diff mean {dd.mean():+.1f}, rms {np.sqrt((dd ** 2).mean()):.1f}, "
              f"sd {dd.std():.1f}, max |{np.abs(dd).max():.1f}|; GPS bearing uncertainty ~{np.mean([x['gps_err'] for x in sel]):.1f} deg")
        if len(sel) >= 3:
            k, b = np.polyfit([x["gps"] for x in sel], [x["meas"] for x in sel], 1)
            print(f"  fit measured = {k:.2f} * GPS {b:+.1f}  (1.00 and 0 if the scale and the 0 deg line are right)")


if __name__ == "__main__":
    main()
