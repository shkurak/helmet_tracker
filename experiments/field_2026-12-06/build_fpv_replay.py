#!/usr/bin/env python3
"""Build standalone interactive FPV Goggles Replay HTML for all 4-antenna field tests
(2026-12-06 and 2026-12-13).

Usage:
    python3 experiments/field_2026-12-06/build_fpv_replay.py
    python3 experiments/field_2026-12-06/build_fpv_replay.py \
        --outdoor-az cal/head_curve_4ant_field_20261206.json \
        --outdoor-el cal/head_el_4ant_model_20261205.json
"""
import argparse
import csv
import datetime
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_ALIGNED = ROOT / 'experiments/field_2026-12-06/aligned_flights.json'
DEFAULT_DIR_1213 = ROOT / 'logs/field_2026-12-13'
DEFAULT_CAL_AZ = ROOT / 'cal/head_curve_4ant_model_20261205.json'
DEFAULT_CAL_EL = ROOT / 'cal/head_el_4ant_model_20261205.json'
DEFAULT_OUTDOOR_AZ = ROOT / 'cal/head_curve_4ant_field_20261206.json'
DEFAULT_OUTDOOR_EL = ROOT / 'cal/head_el_4ant_model_20261205.json'
DEFAULT_OUT = ROOT / 'experiments/field_2026-12-06/fpv_replay.html'


def wrap180(deg):
    return ((deg + 180.0) % 360.0) - 180.0


def _interp_sorted(t, ts, ys):
    """Linear interpolation on sorted lists ts, ys."""
    if t <= ts[0]:
        return ys[0]
    if t >= ts[-1]:
        return ys[-1]
    lo, hi = 0, len(ts) - 1
    while hi - lo > 1:
        mid = (lo + hi) >> 1
        if ts[mid] <= t:
            lo = mid
        else:
            hi = mid
    dt = ts[hi] - ts[lo]
    if dt <= 0:
        return ys[lo]
    f = (t - ts[lo]) / dt
    return ys[lo] + f * (ys[hi] - ys[lo])


def _load_edgetx_csv(csv_path, dt_pi_minus_csv):
    ts, lats, lons, alts, spds = [], [], [], [], []
    with open(csv_path, encoding='utf-8') as f:
        rdr = csv.reader(f)
        next(rdr)
        for row in rdr:
            if len(row) < 20 or not row[16] or ' ' not in row[16]:
                continue
            dt = datetime.datetime.strptime(f'{row[0]} {row[1]}', '%Y-%m-%d %H:%M:%S.%f')
            t_pi = dt.replace(tzinfo=datetime.timezone.utc).timestamp() - 7200.0 + dt_pi_minus_csv
            la, lo = map(float, row[16].split())
            alt = float(row[19]) if row[19] else 0.0
            spd = float(row[17]) / 3.6 if row[17] else 0.0
            ts.append(t_pi)
            lats.append(la)
            lons.append(lo)
            alts.append(alt)
            spds.append(spd)
    return ts, lats, lons, alts, spds


def _compute_live_rows(samples):
    """Compute exact live state across full ~20.8 Hz stream so COAST & ACQ mirror Pi OSD."""
    live_rows = []
    last_sh, last_el = None, None
    last_banner = 1  # 0=LOCK, 1=SIDE, 2=UP, 3=WEAK
    for x in samples:
        snr_best = max(x['snr_l'], x['snr_c'], x['snr_r'])
        if x['shown'] is not None:
            st = 0  # LOCK
            sh, el = x['shown'], x['el_shown']
            last_sh, last_el = sh, el
            last_banner = 0
        elif not x['weak']:
            st = 4  # COAST (OSD holds last locked bearing/el)
            sh, el = last_sh, last_el
        elif x['overhead']:
            st = 2  # UP
            sh, el = None, None
            last_banner = 2
        elif x['sidelobe']:
            st = 1  # SIDE
            sh, el = None, None
            last_banner = 1
        else:
            if snr_best >= 3.0:
                st = 5  # ACQUIRING (OSD holds previous banner)
            else:
                st = 3  # WEAK
                last_banner = 3
            sh, el = None, None
        live_rows.append((st, last_banner, sh, el))
    return live_rows


def _pack_rows_from_samples(samples, stride=2, hdg_shift_deg=0.0, use_imu_h=False, tare_roll=True):
    live_rows = _compute_live_rows(samples)
    idx = list(range(0, len(samples), stride))
    if idx[-1] != len(samples) - 1:
        idx.append(len(samples) - 1)
    rolls_sorted = sorted(float(x['imu_r']) for x in samples)
    roll_tare = rolls_sorted[len(rolls_sorted) // 2] if (tare_roll and rolls_sorted) else 0.0

    # Compact tuple per frame (27 fields):
    # [0:t, 1:e, 2:n, 3:d, 4:h(rel_alt), 5:v, 6:taz, 7:tel(bore),
    #  8:sl, 9:sc, 10:sr, 11:su, 12:drc, 13:dlc, 14:del,
    #  15:sh, 16:el, 17:res, 18:g, 19:st, 20:bnr, 21:ip, 22:ir, 23:capms, 24:ih, 25:rxe, 26:rxn]
    rows = []
    for i in idx:
        x = samples[i]
        st, bnr, sh, el = live_rows[i]
        galt_m = float(x['galt_m'])
        dist_m = float(x['dist_m'])
        imu_p = float(x['imu_p'])
        imu_h = float(x.get('imu_h', 0.0)) if use_imu_h else 0.0
        true_az = wrap180(float(x['true_az']) + hdg_shift_deg)
        true_el_hor = math.degrees(math.atan2(galt_m, max(dist_m, 0.5)))
        true_el_bore = true_el_hor - imu_p
        rows.append([
            round(x['t_gps'], 2),
            round(x['e_m'], 1),
            round(x['n_m'], 1),
            round(dist_m, 1),
            round(galt_m, 1),
            round(x['spd_ms'], 1),
            round(true_az, 1),
            round(true_el_bore, 1),
            round(x['snr_l'], 1),
            round(x['snr_c'], 1),
            round(x['snr_r'], 1),
            None if x['snr_u'] is None else round(x['snr_u'], 1),
            round(x['d_rc'], 2),
            round(x['d_lc'], 2),
            None if x['d_el'] is None else round(x['d_el'], 2),
            None if sh is None else round(sh, 1),
            None if el is None else round(el, 1),
            round(x['res_db'], 2),
            int(x['gain']),
            st,
            bnr,
            round(imu_p, 1),
            round(float(x['imu_r']) - roll_tare, 1),
            round(x['cap_s'] * 1000.0, 1),
            round(imu_h, 1),
            round(float(x.get('rx_e', 0.0)), 1),
            round(float(x.get('rx_n', 0.0)), 1),
        ])
    return rows


def build_compact_pack(pack_obj, stride=2, hdg_shift_deg=0.0,
                       short_label='', date_str='2026-12-06', subtitle='',
                       bore_brg_tn=142.2, road_brg_tn=141.5, hero_t=0.0,
                       events=None, live_label='Live (1205 Model)'):
    """Downsample ~20.8 Hz aligned samples to ~10.4 Hz using true GPS altitude (galt_m)."""
    samples = pack_obj['samples']
    rows = _pack_rows_from_samples(samples, stride=stride, hdg_shift_deg=hdg_shift_deg, use_imu_h=False)
    meta = pack_obj['meta']
    max_galt = max(float(x['galt_m']) for x in samples)
    return {
        'name': meta['name'],
        'short_label': short_label or meta['name'],
        'date': date_str,
        'subtitle': subtitle,
        'live_label': live_label,
        'bore_brg_tn': round(bore_brg_tn, 2),
        'road_brg_tn': None if road_brg_tn is None else round(road_brg_tn, 2),
        'airborne_rx': False,
        'hero_t': round(hero_t, 1),
        'events': events or [{'label': 'Start', 't': 0.0}],
        'dur_s': round(meta['dur_s'], 1),
        'max_dist_m': round(meta['max_dist_pi_m'], 1),
        'max_alt_m': round(max_galt, 1),
        'imu_p_med': round(meta['imu_pitch_med'], 1),
        'imu_r_med': round(meta['imu_roll_med'], 1),
        'n_orig': len(samples),
        'frames': rows,
    }


def _auto_events_and_hero(rows):
    """Pick informative jump timestamps (Start, Peak Alt, High El, Max Dist, Best Lock)."""
    if not rows:
        return [{'label': 'Start', 't': 0.0}], 0.0
    t_end = rows[-1][0]
    i_max_d = max(range(len(rows)), key=lambda i: rows[i][3])
    i_max_h = max(range(len(rows)), key=lambda i: abs(rows[i][4]))
    # Best locked front-sector frame with elevation measurement for hero view
    locked_el = [
        i for i, r in enumerate(rows)
        if r[15] is not None and r[16] is not None and abs(r[6]) <= 35.0 and r[3] >= 15.0
    ]
    if locked_el:
        i_high_el = max(locked_el, key=lambda i: abs(rows[i][7]))
        i_hero = max(locked_el, key=lambda i: (abs(rows[i][7]) >= 12.0, rows[i][3]))
    else:
        i_high_el = i_max_h
        i_hero = len(rows) // 2

    raw_evs = [
        ('Start', 0.0),
        (f'Peak {rows[i_max_h][4]:.0f}m', rows[i_max_h][0]),
        (f'El {rows[i_high_el][7]:+.0f}°', rows[i_high_el][0]),
        (f'Max {rows[i_max_d][3]:.0f}m', rows[i_max_d][0]),
        ('End', t_end),
    ]
    # Deduplicate events closer than 3 s
    events = []
    for lbl, t in raw_evs:
        if all(abs(t - e['t']) >= 3.0 for e in events):
            events.append({'label': lbl, 't': round(t, 1)})
    events.sort(key=lambda e: e['t'])
    return events, round(rows[i_hero][0], 1)


def build_13dec_stationary_pack(csv_path, jsonl_path, dt_pi_minus_csv, bore_brg_tn,
                                short_label, name, subtitle, stride=2,
                                h_lat=49.161983, h_lon=28.592049,
                                live_label='Live (1205 Model)'):
    ct, cla, clo, calt, cspd = _load_edgetx_csv(csv_path, dt_pi_minus_csv)
    samples = []
    t0 = None
    with open(jsonl_path, encoding='utf-8') as f:
        for line in f:
            r = json.loads(line)
            if r.get('mode') != 'scan_lock' or abs(r.get('mhz', 0) - 5658) > 5:
                continue
            if r.get('snr_c') is None:
                continue
            t = float(r['t'])
            if t < ct[0] - 0.5 or t > ct[-1] + 0.5:
                continue
            if t0 is None:
                t0 = t
            d_lat = _interp_sorted(t, ct, cla)
            d_lon = _interp_sorted(t, ct, clo)
            d_alt = _interp_sorted(t, ct, calt)
            d_spd = _interp_sorted(t, ct, cspd)
            n_m = math.radians(d_lat - h_lat) * 6371000.0
            e_m = math.radians(d_lon - h_lon) * 6371000.0 * math.cos(math.radians(h_lat))
            dist_m = math.hypot(e_m, n_m)
            brg_tn = math.degrees(math.atan2(e_m, n_m)) % 360.0
            true_az = wrap180(bore_brg_tn - brg_tn)
            imu = r.get('imu') or {}
            imu_p = float(imu.get('pitch') or 0.0)
            imu_r = float(imu.get('roll') or 0.0)
            samples.append({
                't_gps': t - t0,
                'e_m': e_m,
                'n_m': n_m,
                'dist_m': dist_m,
                'galt_m': d_alt,
                'spd_ms': d_spd,
                'true_az': true_az,
                'snr_r': float(r['snr1']),
                'snr_l': float(r['snr2']),
                'snr_c': float(r['snr_c']),
                'snr_u': None if r.get('snr_el') is None else float(r['snr_el']),
                'd_rc': float(r['d_rc']),
                'd_lc': float(r['d_lc']),
                'd_el': None if r.get('d_el') is None else float(r['d_el']),
                'shown': r.get('shown'),
                'el_shown': r.get('el_shown'),
                'res_db': float(r.get('res_db') or 0.0),
                'gain': int(r.get('gain') or 0),
                'weak': bool(r.get('weak', False)),
                'overhead': bool(r.get('overhead', False)),
                'sidelobe': bool(r.get('sidelobe', False)),
                'imu_p': imu_p,
                'imu_r': imu_r,
                'imu_h': 0.0,
                'cap_s': float(r.get('cap_s') or 0.04),
            })
    if not samples:
        return None
    rows = _pack_rows_from_samples(samples, stride=stride, hdg_shift_deg=0.0, use_imu_h=False)
    events, hero_t = _auto_events_and_hero(rows)
    ps = sorted(x['imu_p'] for x in samples)
    rs = sorted(x['imu_r'] for x in samples)
    return {
        'name': name,
        'short_label': short_label,
        'date': '2026-12-13',
        'subtitle': subtitle,
        'live_label': live_label,
        'bore_brg_tn': round(bore_brg_tn, 2),
        'road_brg_tn': None,
        'airborne_rx': False,
        'hero_t': hero_t,
        'events': events,
        'dur_s': round(samples[-1]['t_gps'], 1),
        'max_dist_m': round(max(x['dist_m'] for x in samples), 1),
        'max_alt_m': round(max(x['galt_m'] for x in samples), 1),
        'imu_p_med': round(ps[len(ps) // 2], 1),
        'imu_r_med': round(rs[len(rs) // 2], 1),
        'n_orig': len(samples),
        'frames': rows,
    }


def build_13dec_airborne_rx_pack(jsonl_path, drone_csv_path, dt_pi_minus_csv,
                                 short_label, name, subtitle, stride=2,
                                 live_label='Live (1213 −9 dB El)'):
    """Align moving airborne Pi RX (jsonl) with moving 7-inch target drone (EdgeTX CSV).

    Fuses 200 Hz Pi BMI160 gyro heading with FC magnetometer (fc_yaw) and fast-forward
    GPS course_deg to produce drift-free True North heading at every frame.
    """
    ct, cla, clo, calt, cspd = _load_edgetx_csv(drone_csv_path, dt_pi_minus_csv)
    if not ct:
        return None
    # Common ENU origin = 7-inch drone starting position
    org_lat, org_lon = cla[0], clo[0]
    cos_lat = math.cos(math.radians(org_lat))

    raw_recs = []
    with open(jsonl_path, encoding='utf-8') as f:
        for line in f:
            r = json.loads(line)
            if r.get('mode') != 'scan_lock' or abs(r.get('mhz', 0) - 5658) > 5:
                continue
            if r.get('snr_c') is None:
                continue
            g = r.get('gps') or {}
            if g.get('fix', 0) < 2 or abs(g.get('lat', 0) - 49.16) > 0.1:
                continue
            if g.get('fc_yaw') is None:
                continue
            imu = r.get('imu') or {}
            if imu.get('heading') is None:
                continue
            t = float(r['t'])
            if t < ct[0] - 0.5 or t > ct[-1] + 0.5:
                continue
            raw_recs.append((t, r, g, imu))
    if not raw_recs:
        return None

    # Complementary yaw fusion: smooth BMI160 gyro + FC magnetometer (fc_yaw) + GPS course (>= 5 m/s)
    prev_ih = float(raw_recs[0][3]['heading'])
    ih_unwrapped = prev_ih
    off = wrap180(float(raw_recs[0][2]['fc_yaw']) - ih_unwrapped)
    fused_hdgs = []
    for _, _, g, imu in raw_recs:
        ih = float(imu['heading'])
        ih_unwrapped += wrap180(ih - prev_ih)
        prev_ih = ih
        fy = float(g['fc_yaw'])
        err = wrap180(fy - (ih_unwrapped + off))
        spd = float(g.get('speed_ms') or 0.0)
        if spd >= 5.0 and g.get('course_deg') is not None:
            err_c = wrap180(float(g['course_deg']) - (ih_unwrapped + off))
            err = 0.7 * err + 0.3 * err_c
        off += 0.04 * err
        fused_hdgs.append((ih_unwrapped + off) % 360.0)

    samples = []
    t0 = raw_recs[0][0]
    for (t, r, g, imu), hdg_tn in zip(raw_recs, fused_hdgs):
        # RX (Raspberry Pi carrier) position in field ENU
        rx_lat, rx_lon = float(g['lat']), float(g['lon'])
        rx_alt = float(g.get('baro_alt_m') or 0.0)
        rx_n = math.radians(rx_lat - org_lat) * 6371000.0
        rx_e = math.radians(rx_lon - org_lon) * 6371000.0 * cos_lat

        # Target (7-inch drone) position in field ENU
        d_lat = _interp_sorted(t, ct, cla)
        d_lon = _interp_sorted(t, ct, clo)
        d_alt = _interp_sorted(t, ct, calt)
        d_n = math.radians(d_lat - org_lat) * 6371000.0
        d_e = math.radians(d_lon - org_lon) * 6371000.0 * cos_lat

        # Relative vector (target - RX)
        rel_e = d_e - rx_e
        rel_n = d_n - rx_n
        rel_alt = d_alt - rx_alt
        dist_m = math.hypot(rel_e, rel_n)
        brg_tn = math.degrees(math.atan2(rel_e, rel_n)) % 360.0
        imu_p = float(imu.get('pitch') or 0.0)
        imu_r = float(imu.get('roll') or 0.0)
        true_az = wrap180(hdg_tn - brg_tn)
        samples.append({
            't_gps': t - t0,
            'e_m': d_e,
            'n_m': d_n,
            'rx_e': rx_e,
            'rx_n': rx_n,
            'dist_m': dist_m,
            'galt_m': rel_alt,  # target altitude relative to airborne RX
            'spd_ms': float(g.get('speed_ms') or 0.0),
            'true_az': true_az,
            'snr_r': float(r['snr1']),
            'snr_l': float(r['snr2']),
            'snr_c': float(r['snr_c']),
            'snr_u': None if r.get('snr_el') is None else float(r['snr_el']),
            'd_rc': float(r['d_rc']),
            'd_lc': float(r['d_lc']),
            'd_el': None if r.get('d_el') is None else float(r['d_el']),
            'shown': r.get('shown'),
            'el_shown': r.get('el_shown'),
            'res_db': float(r.get('res_db') or 0.0),
            'gain': int(r.get('gain') or 0),
            'weak': bool(r.get('weak', False)),
            'overhead': bool(r.get('overhead', False)),
            'sidelobe': bool(r.get('sidelobe', False)),
            'imu_p': imu_p,
            'imu_r': imu_r,
            'imu_h': hdg_tn,
            'cap_s': float(r.get('cap_s') or 0.04),
        })
    if not samples:
        return None
    rows = _pack_rows_from_samples(samples, stride=stride, hdg_shift_deg=0.0, use_imu_h=True)
    events, hero_t = _auto_events_and_hero(rows)
    ps = sorted(x['imu_p'] for x in samples)
    rs = sorted(x['imu_r'] for x in samples)
    return {
        'name': name,
        'short_label': short_label,
        'date': '2026-12-13',
        'subtitle': subtitle,
        'live_label': live_label,
        'bore_brg_tn': 0.0,  # f[24] holds full fused True North heading
        'road_brg_tn': None,
        'airborne_rx': True,
        'hero_t': hero_t,
        'events': events,
        'dur_s': round(samples[-1]['t_gps'], 1),
        'max_dist_m': round(max(x['dist_m'] for x in samples), 1),
        'max_alt_m': round(max(abs(x['galt_m']) for x in samples), 1),
        'imu_p_med': round(ps[len(ps) // 2], 1),
        'imu_r_med': round(rs[len(rs) // 2], 1),
        'n_orig': len(samples),
        'frames': rows,
    }


def slim_cal_az(raw):
    ang = [round(float(v), 2) for v in raw['angle_deg']]
    d_rc = [round(float(v), 3) for v in raw['d_rc']]
    d_lc = [round(float(v), 3) for v in raw['d_lc']]
    i0 = min(range(len(ang)), key=lambda i: abs(ang[i]))
    d0 = round(d_rc[i0] - d_lc[i0], 3)
    out = {
        'angle_deg': ang,
        'd_rc': d_rc,
        'd_lc': d_lc,
        'd0': d0,
        'model': raw.get('model', 'cal_az'),
    }
    if 'fit_params' in raw and 'hdg_tn_fit' in raw['fit_params']:
        out['hdg_tn_fit'] = round(float(raw['fit_params']['hdg_tn_fit']), 2)
    return out


def slim_cal_el(raw):
    return {
        'angle_deg': [round(float(v), 2) for v in raw['angle_deg']],
        'delta_db': [round(float(v), 3) for v in raw['delta_db']],
        'el_ref': raw.get('el_ref', 'c'),
        'model': raw.get('model', 'cal_el'),
    }


def main():
    ap = argparse.ArgumentParser(description='Build interactive FPV goggles replay HTML across all field logs.')
    ap.add_argument('--aligned', type=Path, default=DEFAULT_ALIGNED)
    ap.add_argument('--dir-1213', type=Path, default=DEFAULT_DIR_1213)
    ap.add_argument('--model-az', type=Path, default=DEFAULT_CAL_AZ)
    ap.add_argument('--model-el', type=Path, default=DEFAULT_CAL_EL)
    ap.add_argument('--outdoor-az', type=Path, default=DEFAULT_OUTDOOR_AZ if DEFAULT_OUTDOOR_AZ.exists() else None)
    ap.add_argument('--outdoor-el', type=Path, default=DEFAULT_OUTDOOR_EL if DEFAULT_OUTDOOR_EL.exists() else None)
    ap.add_argument('--out', type=Path, default=DEFAULT_OUT)
    ap.add_argument('--stride', type=int, default=2)
    args = ap.parse_args()

    aligned = json.loads(args.aligned.read_text())
    model_az = slim_cal_az(json.loads(args.model_az.read_text()))
    model_el = slim_cal_el(json.loads(args.model_el.read_text()))
    outdoor_az = slim_cal_az(json.loads(args.outdoor_az.read_text())) if args.outdoor_az else None
    outdoor_el = slim_cal_el(json.loads(args.outdoor_el.read_text())) if args.outdoor_el else None

    road_brg = float(aligned['geometry']['road_brg_tn'])
    bore_brg = float(outdoor_az['hdg_tn_fit']) if (outdoor_az and 'hdg_tn_fit' in outdoor_az) else road_brg
    hdg_shift = bore_brg - road_brg

    ev_dec06_p2 = [
        {'label': 'Takeoff', 't': 0.0},
        {'label': 'Fly-past 5m', 't': 8.4},
        {'label': 'Outbound 500m', 't': 45.0},
        {'label': 'High 57m', 't': 65.4},
        {'label': '1.03 km Lock', 't': 80.0},
        {'label': 'Max 1.08 km', 't': 84.8},
        {'label': 'SIDE Fix #1', 't': 99.0},
        {'label': 'Return 56m', 't': 119.5},
        {'label': 'SIDE Fix #2', 't': 127.0},
        {'label': 'Return Turn', 't': 139.5},
    ]
    ev_dec06_p1 = [
        {'label': 'Takeoff', 't': 0.0},
        {'label': 'Fly-past 11m', 't': 10.3},
        {'label': 'Enters FOV', 't': 10.9},
        {'label': 'SIDE Fix', 't': 14.5},
        {'label': 'Max 134m', 't': 18.4},
    ]

    packs = {}
    order = []

    # 2026-12-13 Field Flights
    d13 = args.dir_1213
    if d13.exists():
        f2_csv = d13 / 'radio_logs/FPV DRONE-2026-12-13-151938.csv'
        f2_log = d13 / 'head_scan_20261213_1510.jsonl'
        if f2_csv.exists() and f2_log.exists():
            p = build_13dec_stationary_pack(
                f2_csv, f2_log, dt_pi_minus_csv=-26.5, bore_brg_tn=256.0,
                short_label='13 Dec · F2 (166s / 220m)',
                name='2026-12-13 Flight 2 (3D)',
                subtitle='True CRSF GPS vs 4-port DF · Stationary RX 256.0° TN (dt −26.5s) · 0–56 m AGL · FOV 110°×70°',
                stride=args.stride,
            )
            if p:
                packs['dec13_f2'] = p
                order.append('dec13_f2')

        f1_csv = d13 / 'radio_logs/FPV DRONE-2026-12-13-150542.csv'
        f1_log = d13 / 'head_scan_20261213_1236.jsonl'
        if f1_csv.exists() and f1_log.exists():
            p = build_13dec_stationary_pack(
                f1_csv, f1_log, dt_pi_minus_csv=-27.0, bore_brg_tn=258.0,
                short_label='13 Dec · F1 (95s / 20m)',
                name='2026-12-13 Flight 1 (Close Hover)',
                subtitle='True CRSF GPS vs 4-port DF · Stationary RX 258.0° TN (dt −27.0s) · Close-range 5–20 m · FOV 110°×70°',
                stride=args.stride,
            )
            if p:
                packs['dec13_f1'] = p
                order.append('dec13_f1')

        f3_csv = d13 / 'radio_logs/FPV DRONE-2026-12-13-160633.csv'
        f3_log = d13 / 'head_scan_20261213_1541.jsonl'
        if f3_csv.exists() and f3_log.exists():
            p = build_13dec_airborne_rx_pack(
                f3_log, f3_csv, dt_pi_minus_csv=-1412.6,
                short_label='13 Dec · F3 Air RX (216s / 157m)',
                name='2026-12-13 Flight 3 (Airborne RX + 7" Drone)',
                subtitle='Both moving: Pi RX (0–33 m AGL, fused gyro+mag+GPS heading) tracking 7" drone (0–23 m AGL near start)',
                stride=args.stride,
            )
            if p:
                packs['dec13_f3'] = p
                order.append('dec13_f3')

    # 2026-12-06 Field Flights
    packs['dec06_p2'] = build_compact_pack(
        aligned['pack2'], stride=args.stride, hdg_shift_deg=hdg_shift,
        short_label='6 Dec · Pack 2 (147s / 1.08 km)',
        date_str='2026-12-06',
        subtitle=f'True GPS position & altitude (galt_m) vs 4-port DF · Boresight {bore_brg:.1f}° TN (+{hdg_shift:.1f}° from {road_brg:.1f}° road) · FOV 110°×70°',
        bore_brg_tn=bore_brg, road_brg_tn=road_brg, hero_t=80.0, events=ev_dec06_p2,
    )
    order.append('dec06_p2')

    packs['dec06_p1'] = build_compact_pack(
        aligned['pack1'], stride=args.stride, hdg_shift_deg=hdg_shift,
        short_label='6 Dec · Pack 1 (18.5s / 134m)',
        date_str='2026-12-06',
        subtitle=f'True GPS position & altitude (galt_m) vs 4-port DF · Boresight {bore_brg:.1f}° TN (+{hdg_shift:.1f}° from {road_brg:.1f}° road) · FOV 110°×70°',
        bore_brg_tn=bore_brg, road_brg_tn=road_brg, hero_t=14.5, events=ev_dec06_p1,
    )
    order.append('dec06_p1')

    dataset = {
        'order': order,
        'default_pack': order[0],
        'geometry': {
            'road_brg_tn': round(road_brg, 3),
            'bore_brg_tn': round(bore_brg, 3),
            'pi_lat': round(aligned['geometry']['pi_lat'], 6),
            'pi_lon': round(aligned['geometry']['pi_lon'], 6),
        },
        **packs,
    }

    html = HTML_TEMPLATE
    html = html.replace('__CAL_AZ_JSON__', json.dumps(model_az, separators=(',', ':')))
    html = html.replace('__CAL_EL_JSON__', json.dumps(model_el, separators=(',', ':')))
    html = html.replace('__OUTDOOR_AZ_JSON__', 'null' if outdoor_az is None else json.dumps(outdoor_az, separators=(',', ':')))
    html = html.replace('__OUTDOOR_EL_JSON__', 'null' if outdoor_el is None else json.dumps(outdoor_el, separators=(',', ':')))
    html = html.replace('__FLIGHTS_JSON__', json.dumps(dataset, separators=(',', ':')))

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(html, encoding='utf-8')
    print(f'Wrote {args.out} ({len(html)/1024:.1f} KB)')
    for k in order:
        pk = packs[k]
        print(f"  {k:10s}: {len(pk['frames']):4d} frames ({pk['dur_s']:5.1f} s, max {pk['max_dist_m']:.0f} m, alt {pk['max_alt_m']:.0f} m) — {pk['short_label']}")


HTML_TEMPLATE = r'''<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>FPV Goggles Replay — 4-Antenna Inverted-T Field Tests (Dec 2026)</title>
  <script src="https://www.gstatic.com/antigravity/web/dev/tailwindcss.min.js"></script>
  <style>
    body { user-select: none; }
    .tabular-nums { font-variant-numeric: tabular-nums; }
    .hud-canvas { display: block; width: 100%; height: 100%; }
    input[type="range"] { cursor: pointer; }
  </style>
</head>
<body class="bg-[var(--background)] text-[var(--foreground)] antialiased m-0 p-3 md:p-4">
  <div class="max-w-[1440px] mx-auto space-y-3">

    <!-- Top Header & Controls Bar -->
    <header class="bg-[var(--card)] border border-[var(--border)] rounded-xl px-4 py-3 flex flex-wrap items-center justify-between gap-3">
      <div class="min-w-0">
        <div class="flex flex-wrap items-center gap-2">
          <h1 class="text-base font-semibold tracking-tight text-[var(--foreground)]">
            FPV Goggles Replay · 4-Antenna Inverted-T
          </h1>
          <span id="hdr-badge" class="inline-flex items-center px-2 py-0.5 rounded-full text-xs font-mono font-medium bg-[var(--secondary)] text-[var(--secondary-foreground)] border border-[var(--border)]">
            5658 MHz R1 · 2026-12-13
          </span>
        </div>
        <p id="hdr-subtitle" class="text-xs text-[var(--muted-foreground)] mt-0.5">
          True GPS azimuth &amp; elevation vs. 4-port DF estimator · FOV 110°×70°
        </p>
      </div>

      <div class="flex flex-wrap items-center gap-2">
        <!-- Dynamic Flight Switcher -->
        <div id="pack-switcher" class="inline-flex flex-wrap rounded-lg border border-[var(--border)] bg-[var(--background)] p-0.5 text-xs gap-0.5" role="group" aria-label="Flight Log"></div>

        <!-- Estimator Mode Switcher -->
        <div class="inline-flex rounded-lg border border-[var(--border)] bg-[var(--background)] p-0.5 text-xs" role="group" aria-label="Estimator Mode">
          <button id="btn-mode-live" type="button" class="px-2.5 py-1 rounded-md font-medium transition-colors">
            Live
          </button>
          <button id="btn-mode-cal" type="button" class="px-2.5 py-1 rounded-md font-medium transition-colors">
            Rec Cal
          </button>
          <button id="btn-mode-both" type="button" class="px-2.5 py-1 rounded-md font-medium transition-colors">
            Compare Both
          </button>
        </div>
      </div>
    </header>

    <!-- Main Dashboard Grid -->
    <div class="grid grid-cols-1 xl:grid-cols-12 gap-3 items-start">

      <!-- Left Column: FPV Viewport + Playback Controls -->
      <div class="xl:col-span-8 flex flex-col gap-3">

        <!-- Main FPV Goggles Viewport Card -->
        <section class="bg-[var(--card)] border border-[var(--border)] rounded-xl overflow-hidden">
          <!-- Viewport Toolbar & Legend -->
          <div class="px-3.5 py-2 border-b border-[var(--border)] flex flex-wrap items-center justify-between gap-2 text-xs">
            <div class="flex flex-wrap items-center gap-3">
              <span class="inline-flex items-center gap-1.5 font-medium text-[var(--foreground)]">
                <span id="dot-true" class="w-2.5 h-2.5 rounded-full inline-block"></span>
                TRUE (GPS alt)
              </span>
              <span id="leg-live" class="inline-flex items-center gap-1.5 font-medium text-[var(--foreground)]">
                <span id="dot-live" class="w-2.5 h-2.5 rotate-45 inline-block"></span>
                LIVE Model
              </span>
              <span id="leg-cal" class="inline-flex items-center gap-1.5 font-medium text-[var(--foreground)]">
                <span id="dot-cal" class="w-2.5 h-2.5 rounded-sm inline-block border-2"></span>
                <span id="leg-cal-label">OUTDOOR Cal (2026-12-06 Fit)</span>
              </span>
            </div>

            <div class="flex flex-wrap items-center gap-1.5">
              <button id="tog-ants" type="button" class="px-2 py-0.5 rounded-md border text-xs font-medium transition-colors">
                L/C/R/U Beams
              </button>
              <button id="tog-trail" type="button" class="px-2 py-0.5 rounded-md border text-xs font-medium transition-colors">
                3D Trail
              </button>
              <button id="tog-osd" type="button" class="px-2 py-0.5 rounded-md border text-xs font-medium transition-colors">
                FPV OSD
              </button>
            </div>
          </div>

          <!-- FPV Canvas Container -->
          <div class="relative w-full aspect-[16/10] min-h-[340px]">
            <canvas id="fpv-canvas" class="hud-canvas"></canvas>
          </div>
        </section>

        <!-- Playback & Timeline Scrubber Card -->
        <section class="bg-[var(--card)] border border-[var(--border)] rounded-xl p-3.5 space-y-3">
          <!-- Timeline Header & Legend -->
          <div class="flex flex-wrap items-center justify-between gap-2 text-xs">
            <div class="flex items-center gap-3 font-mono tabular-nums">
              <span id="time-readout" class="font-semibold text-[var(--foreground)]">01:20.0 / 02:27.4</span>
              <span id="frame-readout" class="text-[var(--muted-foreground)]">Frame 832 / 1523</span>
            </div>
            <div class="flex flex-wrap items-center gap-3 text-xs text-[var(--muted-foreground)]">
              <span class="inline-flex items-center gap-1"><span id="sw-lock" class="w-2.5 h-2 rounded-sm inline-block"></span>LOCKED</span>
              <span class="inline-flex items-center gap-1"><span id="sw-side" class="w-2.5 h-2 rounded-sm inline-block"></span>SIDE</span>
              <span class="inline-flex items-center gap-1"><span id="sw-up" class="w-2.5 h-2 rounded-sm inline-block"></span>UP</span>
              <span class="inline-flex items-center gap-1"><span id="sw-weak" class="w-2.5 h-2 rounded-sm inline-block"></span>WEAK</span>
            </div>
          </div>

          <!-- Interactive Color-Coded Timeline Canvas -->
          <div class="relative w-full h-[56px] rounded-lg overflow-hidden border border-[var(--border)] bg-[var(--background)] cursor-pointer touch-none">
            <canvas id="timeline-canvas" class="hud-canvas"></canvas>
            <div id="timeline-tip" class="hidden pointer-events-none absolute top-1 px-2 py-0.5 rounded text-xs font-mono bg-[var(--card)] text-[var(--foreground)] border border-[var(--border)] shadow-sm whitespace-nowrap"></div>
          </div>

          <!-- Transport Controls + Speed -->
          <div class="flex flex-wrap items-center justify-between gap-2">
            <div class="flex items-center gap-1.5">
              <button id="btn-restart" type="button" title="Restart at 0.0 s (R)"
                class="px-2 py-1.5 rounded-lg border border-[var(--border)] bg-[var(--background)] hover:bg-[var(--accent)] text-xs font-medium text-[var(--foreground)] transition-colors">
                ↺ 0s
              </button>
              <button id="btn-prev" type="button" title="Previous frame (Left Arrow, Shift for -1s)"
                class="px-2.5 py-1.5 rounded-lg border border-[var(--border)] bg-[var(--background)] hover:bg-[var(--accent)] text-xs font-mono text-[var(--foreground)] transition-colors">
                ◀
              </button>
              <button id="btn-play" type="button" title="Play / Pause (Space)"
                class="px-3.5 py-1.5 rounded-lg bg-[var(--primary)] text-[var(--primary-foreground)] text-xs font-semibold min-w-[84px] transition-opacity hover:opacity-90">
                ▶ Play
              </button>
              <button id="btn-next" type="button" title="Next frame (Right Arrow, Shift for +1s)"
                class="px-2.5 py-1.5 rounded-lg border border-[var(--border)] bg-[var(--background)] hover:bg-[var(--accent)] text-xs font-mono text-[var(--foreground)] transition-colors">
                ▶
              </button>
            </div>

            <!-- Speed Buttons -->
            <div class="inline-flex rounded-lg border border-[var(--border)] bg-[var(--background)] p-0.5 text-xs font-mono" role="group" aria-label="Playback Speed">
              <button data-speed="0.25" type="button" class="speed-btn px-2 py-1 rounded-md transition-colors">0.25×</button>
              <button data-speed="0.5" type="button" class="speed-btn px-2 py-1 rounded-md transition-colors">0.5×</button>
              <button data-speed="1" type="button" class="speed-btn px-2 py-1 rounded-md transition-colors">1×</button>
              <button data-speed="2" type="button" class="speed-btn px-2 py-1 rounded-md transition-colors">2×</button>
              <button data-speed="4" type="button" class="speed-btn px-2 py-1 rounded-md transition-colors">4×</button>
            </div>
          </div>

          <!-- Clickable Event Jumps -->
          <div class="flex flex-wrap items-center gap-1.5 pt-2 border-t border-[var(--border)]">
            <span class="text-xs font-medium text-[var(--muted-foreground)] mr-1">Jump to:</span>
            <div id="event-buttons" class="flex flex-wrap items-center gap-1.5"></div>
          </div>

          <!-- Live C-Port Fine Trim / Offset Tuner -->
          <div id="cal-tuner-row" class="pt-2.5 border-t border-[var(--border)] flex flex-wrap items-center justify-between gap-3 text-xs">
            <div class="flex flex-wrap items-center gap-2.5">
              <label id="c-offset-label" for="c-offset-slider" class="font-medium text-[var(--foreground)] whitespace-nowrap">
                C-Port Trim (Outdoor Fit)
              </label>
              <input id="c-offset-slider" type="range" min="-3.0" max="4.0" step="0.1" value="0.0"
                class="w-36 accent-[var(--primary)]" />
              <span id="c-offset-val" class="font-mono tabular-nums font-semibold px-1.5 py-0.5 rounded bg-[var(--secondary)] text-[var(--secondary-foreground)] border border-[var(--border)]">
                +0.0 dB
              </span>
              <button id="btn-coff-0" type="button" class="px-2 py-0.5 rounded border border-[var(--border)] bg-[var(--background)] hover:bg-[var(--accent)] text-xs text-[var(--foreground)]">
                0.0 dB Fit
              </button>
              <button id="btn-coff-def" type="button" class="px-2 py-0.5 rounded border border-[var(--border)] bg-[var(--background)] hover:bg-[var(--accent)] text-xs text-[var(--muted-foreground)]">
                +1.0 dB
              </button>
            </div>
            <div id="cal-stats-pill" class="font-mono tabular-nums text-xs text-[var(--muted-foreground)]">
              Front Lock: —
            </div>
          </div>
        </section>
      </div>

      <!-- Right Column: Tactical Map + 4-Ant SNR & Diagnostics + Error Sparkline -->
      <div class="xl:col-span-4 flex flex-col gap-3">

        <!-- Synchronized Top-Down Tactical Map -->
        <section class="bg-[var(--card)] border border-[var(--border)] rounded-xl overflow-hidden">
          <div class="px-3.5 py-2 border-b border-[var(--border)] flex items-center justify-between gap-2 text-xs">
            <span class="font-semibold text-[var(--foreground)]">Top-Down Tactical Map (2D ENU)</span>
            <button id="btn-map-zoom" type="button" class="px-2 py-0.5 rounded border border-[var(--border)] bg-[var(--background)] hover:bg-[var(--accent)] text-xs font-medium text-[var(--foreground)] transition-colors">
              View: Full Track
            </button>
          </div>
          <div class="relative w-full aspect-[4/3] min-h-[225px]">
            <canvas id="map-canvas" class="hud-canvas"></canvas>
          </div>
        </section>

        <!-- Live Telemetry & 4-Antenna SNR Panel -->
        <section class="bg-[var(--card)] border border-[var(--border)] rounded-xl p-3.5 space-y-3">
          <div class="flex items-center justify-between gap-2">
            <h2 class="text-xs font-semibold text-[var(--foreground)]">4-Antenna SNR &amp; RF Diagnostics</h2>
            <span id="rf-rate-badge" class="font-mono tabular-nums text-xs text-[var(--muted-foreground)]">25.6 Hz · 39.1 ms</span>
          </div>

          <!-- 4-Ant Horizontal SNR Bars (0..45 dB) -->
          <div class="space-y-2 text-xs font-mono tabular-nums">
            <div class="grid grid-cols-[62px_1fr_54px] items-center gap-2">
              <span class="text-[var(--muted-foreground)]">L (+30°)</span>
              <div class="relative h-3.5 rounded bg-[var(--background)] border border-[var(--border)] overflow-hidden">
                <div class="snr-thr absolute top-0 bottom-0 left-[6.7%] w-px opacity-50" title="3 dB WEAK threshold"></div>
                <div id="bar-l" class="h-full rounded-r transition-[width] duration-75" style="width:0%;"></div>
              </div>
              <span id="val-l" class="text-right text-[var(--foreground)]">0.0 dB</span>
            </div>

            <div class="grid grid-cols-[62px_1fr_54px] items-center gap-2">
              <span class="text-[var(--muted-foreground)]">C (0°)</span>
              <div class="relative h-3.5 rounded bg-[var(--background)] border border-[var(--border)] overflow-hidden">
                <div class="snr-thr absolute top-0 bottom-0 left-[6.7%] w-px opacity-50"></div>
                <div id="bar-c" class="h-full rounded-r transition-[width] duration-75" style="width:0%;"></div>
              </div>
              <span id="val-c" class="text-right text-[var(--foreground)]">0.0 dB</span>
            </div>

            <div class="grid grid-cols-[62px_1fr_54px] items-center gap-2">
              <span class="text-[var(--muted-foreground)]">R (-30°)</span>
              <div class="relative h-3.5 rounded bg-[var(--background)] border border-[var(--border)] overflow-hidden">
                <div class="snr-thr absolute top-0 bottom-0 left-[6.7%] w-px opacity-50"></div>
                <div id="bar-r" class="h-full rounded-r transition-[width] duration-75" style="width:0%;"></div>
              </div>
              <span id="val-r" class="text-right text-[var(--foreground)]">0.0 dB</span>
            </div>

            <div class="grid grid-cols-[62px_1fr_54px] items-center gap-2">
              <span class="text-[var(--muted-foreground)]">U (+25°)</span>
              <div class="relative h-3.5 rounded bg-[var(--background)] border border-[var(--border)] overflow-hidden">
                <div class="snr-thr absolute top-0 bottom-0 left-[6.7%] w-px opacity-50"></div>
                <div id="bar-u" class="h-full rounded-r transition-[width] duration-75" style="width:0%;"></div>
              </div>
              <span id="val-u" class="text-right text-[var(--muted-foreground)]">—</span>
            </div>
          </div>

          <!-- Instantaneous Telemetry Readout Grid -->
          <div class="grid grid-cols-2 sm:grid-cols-3 xl:grid-cols-2 gap-2 pt-1 border-t border-[var(--border)] text-xs font-mono tabular-nums">
            <div class="rounded-lg bg-[var(--background)] border border-[var(--border)] px-2.5 py-1.5">
              <div class="text-[var(--muted-foreground)] font-sans text-xs">ΔAz Error (Est−True)</div>
              <div id="kpi-daz" class="font-semibold text-[var(--foreground)] mt-0.5">—</div>
            </div>
            <div class="rounded-lg bg-[var(--background)] border border-[var(--border)] px-2.5 py-1.5">
              <div class="text-[var(--muted-foreground)] font-sans text-xs">ΔEl Error (Est−True)</div>
              <div id="kpi-del" class="font-semibold text-[var(--foreground)] mt-0.5">—</div>
            </div>
            <div class="rounded-lg bg-[var(--background)] border border-[var(--border)] px-2.5 py-1.5">
              <div class="text-[var(--muted-foreground)] font-sans text-xs">Fit Residual (≤3.2 dB)</div>
              <div id="kpi-res" class="font-semibold text-[var(--foreground)] mt-0.5">—</div>
            </div>
            <div class="rounded-lg bg-[var(--background)] border border-[var(--border)] px-2.5 py-1.5">
              <div class="text-[var(--muted-foreground)] font-sans text-xs">Pluto AGC Gain</div>
              <div id="kpi-gain" class="font-semibold text-[var(--foreground)] mt-0.5">56 dB</div>
            </div>
            <div class="rounded-lg bg-[var(--background)] border border-[var(--border)] px-2.5 py-1.5">
              <div class="text-[var(--muted-foreground)] font-sans text-xs">True Az / El (Bore)</div>
              <div id="kpi-true" class="font-semibold text-[var(--foreground)] mt-0.5">—</div>
            </div>
            <div class="rounded-lg bg-[var(--background)] border border-[var(--border)] px-2.5 py-1.5">
              <div class="text-[var(--muted-foreground)] font-sans text-xs">Dist / Alt / Spd</div>
              <div id="kpi-kin" class="font-semibold text-[var(--foreground)] mt-0.5">—</div>
            </div>
          </div>
        </section>

        <!-- Rolling Error Sparkline & Summary Card -->
        <section class="bg-[var(--card)] border border-[var(--border)] rounded-xl p-3.5 space-y-2">
          <div class="flex items-center justify-between gap-2 text-xs">
            <h2 class="font-semibold text-[var(--foreground)]">Rolling Error Sparkline (30 s, ±25°)</h2>
            <span id="spark-legend" class="font-mono text-xs text-[var(--muted-foreground)]">Az solid · El dashed</span>
          </div>
          <div class="relative w-full h-[108px] rounded-lg overflow-hidden border border-[var(--border)] bg-[var(--background)]">
            <canvas id="spark-canvas" class="hud-canvas"></canvas>
          </div>
          <div id="pack-summary-grid" class="grid grid-cols-2 gap-2 pt-1 text-xs font-mono tabular-nums">
            <div class="rounded-lg bg-[var(--background)] border border-[var(--border)] px-2.5 py-1.5">
              <div class="text-[var(--muted-foreground)] font-sans text-xs">Live Model (|az|≤45°)</div>
              <div id="sum-live" class="text-[var(--foreground)] mt-0.5">—</div>
            </div>
            <div class="rounded-lg bg-[var(--background)] border border-[var(--border)] px-2.5 py-1.5">
              <div class="text-[var(--muted-foreground)] font-sans text-xs">Outdoor Cal (|az|≤45°)</div>
              <div id="sum-cal" class="text-[var(--foreground)] mt-0.5">—</div>
            </div>
          </div>
        </section>

      </div>
    </div>
  </div>

<script>
'use strict';

// =========================================================================
// 1. DROP-IN CALIBRATION CONFIGURATION (Model vs Outdoor Fitted Curves)
// =========================================================================
// Empirical C-port outdoor offset (dB): C measured ~2.8 dB weaker than the
// canonical symmetric model -> compensating subtracts C_OFFSET_DB from
// d_rc (R-C), d_lc (L-C), and d_el (U-C).
const DEFAULT_C_OFFSET_DB = 2.8;

// Canonical 4-antenna model curves flown live on 2026-12-06
const MODEL_CAL_AZ = __CAL_AZ_JSON__;
const MODEL_CAL_EL = __CAL_EL_JSON__;

// Optional drop-in outdoor fitted calibration arrays (set to non-null JSON
// objects with { angle_deg, d_rc, d_lc } and { angle_deg, delta_db } to
// replace the C-offset-shifted model curves seamlessly; slider then acts
// as a live fine trim around the fitted curve).
const OUTDOOR_CAL_AZ = __OUTDOOR_AZ_JSON__;
const OUTDOOR_CAL_EL = __OUTDOOR_EL_JSON__;

// =========================================================================
// 2. EMBEDDED 10.4 Hz FLIGHT DATASET (All Field Logs: 2026-12-06 & 2026-12-13)
// =========================================================================
// Tuple schema per frame:
// [0:t, 1:e, 2:n, 3:d, 4:h, 5:v, 6:taz, 7:tel,
//  8:sl, 9:sc, 10:sr, 11:su, 12:drc, 13:dlc, 14:del,
//  15:sh, 16:el, 17:res, 18:g, 19:st, 20:bnr, 21:ip, 22:ir, 23:capms, 24:ih]
// st: 0=LOCK, 1=SIDE, 2=UP, 3=WEAK, 4=COAST(locked), 5=ACQ(holds bnr)
const FLIGHTS = __FLIGHTS_JSON__;

// =========================================================================
// 3. EXACT 4-ANTENNA ESTIMATOR (Ported 1:1 from src/head_app.py)
// =========================================================================
const SIDELOBE_RES_DB = 3.2;
const ACQUIRE_RES_MARGIN_DB = 0.50;
const ACQUIRE_MAX_AZ_DEG = 42.0;
const ACQUIRE_MAX_JUMP_DEG = 15.0;
const ACQUIRE_MIN_SPREAD_DB = 4.0;
const ANT4_REL_DROP_LO_DB = 14.0;
const ANT4_REL_DROP_HI_DB = 20.0;
const ANT4_REL_FLOOR = 0.05;
const LOCK_SNR_DB = 3.0;
const SHOW_SIGN = -1; // OSD + and > = right; head_app + = left
const OSD_ARROWS = [1, 7, 15, 30];

function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }

function interp1(x, xs, ys) {
  const n = xs.length;
  if (x <= xs[0]) return ys[0];
  if (x >= xs[n - 1]) return ys[n - 1];
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (xs[mid] <= x) lo = mid; else hi = mid;
  }
  const t = (x - xs[lo]) / Math.max(xs[hi] - xs[lo], 1e-12);
  return ys[lo] + t * (ys[hi] - ys[lo]);
}

function medianOf(arr) {
  if (!arr.length) return null;
  const s = arr.slice().sort((a, b) => a - b);
  const m = s.length >> 1;
  return (s.length & 1) ? s[m] : 0.5 * (s[m - 1] + s[m]);
}

function prepareCal4(calObj) {
  const n = calObj.angle_deg.length;
  const idx = Array.from({ length: n }, (_, i) => i)
    .sort((a, b) => calObj.angle_deg[a] - calObj.angle_deg[b]);
  const ang = idx.map(i => calObj.angle_deg[i]);
  const rc = idx.map(i => calObj.d_rc[i]);
  const lc = idx.map(i => calObj.d_lc[i]);
  let i0 = 0, bestAbs = Infinity;
  for (let i = 0; i < n; i++) {
    const a = Math.abs(ang[i]);
    if (a < bestAbs) { bestAbs = a; i0 = i; }
  }
  let lo = 0;
  if (i0 > 0) {
    let mx = -Infinity;
    for (let i = 0; i <= i0; i++) {
      if (rc[i] > mx) { mx = rc[i]; lo = i; }
    }
  }
  let hi = n - 1;
  if (i0 < n - 1) {
    let mx = -Infinity;
    for (let i = i0; i < n; i++) {
      if (lc[i] > mx) { mx = lc[i]; hi = i; }
    }
  }
  if (hi - lo < 2) { lo = 0; hi = n - 1; }
  const aT = ang.slice(lo, hi + 1);
  const rcT = rc.slice(lo, hi + 1);
  const lcT = lc.slice(lo, hi + 1);
  const dense = [], fRc = [], fLc = [];
  const aStart = aT[0], aEnd = aT[aT.length - 1];
  for (let a = aStart; a <= aEnd + 1e-6; a += 0.5) {
    const ar = Math.round(a * 10) / 10;
    dense.push(ar);
    fRc.push(interp1(ar, aT, rcT));
    fLc.push(interp1(ar, aT, lcT));
  }
  return { ang: dense, fRc, fLc };
}

function prepareElCal(elObj) {
  const n = elObj.angle_deg.length;
  const idx = Array.from({ length: n }, (_, i) => i)
    .sort((a, b) => elObj.angle_deg[a] - elObj.angle_deg[b]);
  const ang = idx.map(i => elObj.angle_deg[i]);
  const ddb = idx.map(i => elObj.delta_db[i]);
  return { ang, ddb };
}

function angleFromEl(elCal, delta) {
  const { ang, ddb } = elCal;
  if (delta <= ddb[0]) return ang[0];
  if (delta >= ddb[ddb.length - 1]) return ang[ang.length - 1];
  return interp1(delta, ddb, ang);
}

function angleFrom4Ant(cal4, d_rc, d_lc, snr_r, snr_l, snr_c) {
  const { ang, fRc, fLc } = cal4;
  const peakSnr = Math.max(snr_r, snr_l, snr_c);
  const pMax = Math.max(0.0, d_rc, d_lc);
  const dropSpan = Math.max(ANT4_REL_DROP_HI_DB - ANT4_REL_DROP_LO_DB, 1e-6);

  function portW(s, pRel) {
    if (!Number.isFinite(s)) return ANT4_REL_FLOOR;
    const wAbs = clamp(s / 10.0, 0.15, 1.0);
    const relDrop = Math.min(peakSnr - s, pMax - pRel);
    const wRel = clamp(
      1.0 - (1.0 - ANT4_REL_FLOOR) * (relDrop - ANT4_REL_DROP_LO_DB) / dropSpan,
      ANT4_REL_FLOOR, 1.0
    );
    return Math.min(wAbs, wRel);
  }

  const wr = portW(snr_r, d_rc);
  const wl = portW(snr_l, d_lc);
  const wc = portW(snr_c, 0.0);
  const wrc = wr * wc, wlc = wl * wc, wrl = wr * wl;
  const wSum = wrc + wlc + wrl;
  const wTot = wr + wl + wc;
  const d_rl = d_rc - d_lc;

  const n = ang.length;
  let bestIdx = 0, bestErr = Infinity;
  const errs = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    const erc = d_rc - fRc[i];
    const elc = d_lc - fLc[i];
    const erl = d_rl - (fRc[i] - fLc[i]);
    const e = (wrc * erc * erc + wlc * elc * elc + wrl * erl * erl) / wTot;
    errs[i] = e;
    if (e < bestErr) { bestErr = e; bestIdx = i; }
  }

  let ercI = d_rc - fRc[bestIdx];
  let elcI = d_lc - fLc[bestIdx];
  const erlI = d_rl - (fRc[bestIdx] - fLc[bestIdx]);
  let rmsRes;
  if (d_rc < -2.0 && d_lc < -2.0 && ercI < 0.0 && elcI < 0.0) {
    const cBoost = Math.min(-ercI, -elcI);
    ercI += cBoost;
    elcI += cBoost;
    const num = wrc * ercI * ercI + wlc * elcI * elcI + wrl * erlI * erlI;
    rmsRes = Math.sqrt(Math.max(0.0, num / Math.max(wSum, 1e-9)));
  } else {
    rmsRes = Math.sqrt(Math.max(0.0, errs[bestIdx] * wTot / Math.max(wSum, 1e-9)));
    if (ercI > 0.0 && elcI > 0.0) {
      const wcPair = wrc + wlc;
      if (wcPair > 1e-9) {
        const cRes = Math.sqrt((wrc * ercI * ercI + wlc * elcI * elcI) / wcPair);
        rmsRes = Math.max(rmsRes, cRes);
      }
    }
  }

  let angleDeg = null, side = null;
  if (bestIdx === 0) {
    side = ang[0] > 0 ? 'R' : 'L';
  } else if (bestIdx === n - 1) {
    side = ang[n - 1] > 0 ? 'R' : 'L';
  } else {
    const y0 = errs[bestIdx - 1], y1 = errs[bestIdx], y2 = errs[bestIdx + 1];
    const denom = y0 - 2.0 * y1 + y2;
    const shift = denom > 1e-12 ? clamp(0.5 * (y0 - y2) / denom, -0.5, 0.5) : 0.0;
    const step = ang[bestIdx + 1] - ang[bestIdx];
    angleDeg = ang[bestIdx] + shift * step;
  }
  return { angle: angleDeg, side, res: rmsRes };
}

function sidelobeResThr(snrBest) {
  const slack = Number.isFinite(snrBest) ? Math.max(0.0, (10.0 - snrBest) * 0.15) : 0.0;
  return SIDELOBE_RES_DB + Math.min(1.0, slack);
}

function acquireResThr(snrBest) {
  const base = SIDELOBE_RES_DB - ACQUIRE_RES_MARGIN_DB;
  const slack = Number.isFinite(snrBest) ? Math.max(0.0, (8.0 - snrBest) * 0.05) : 0.0;
  return base + Math.min(0.25, slack);
}

function acquireFitOk(ang4, resDb, snrBest, d_rc, d_lc) {
  if (ang4 === null || Math.abs(ang4) > ACQUIRE_MAX_AZ_DEG || resDb > acquireResThr(snrBest)) {
    return false;
  }
  const spread = Math.max(0.0, d_rc, d_lc) - Math.min(0.0, d_rc, d_lc);
  return spread >= ACQUIRE_MIN_SPREAD_DB;
}

function elLetter(elVal, prev) {
  if (elVal === null || !Number.isFinite(elVal)) return null;
  const enter = 5.5, exit_ = 3.5;
  if (prev !== 'U' && prev !== '-' && prev !== 'D') {
    return elVal > 5.0 ? 'U' : (elVal < -5.0 ? 'D' : '-');
  }
  if (prev === 'U') return elVal < -enter ? 'D' : (elVal < exit_ ? '-' : 'U');
  if (prev === 'D') return elVal > enter ? 'U' : (elVal > -exit_ ? '-' : 'D');
  if (elVal > enter) return 'U';
  if (elVal < -enter) return 'D';
  return '-';
}

function formatOsdLock(brg, elCue) {
  const b = SHOW_SIGN * brg; // + = right, - = left
  let n = 0;
  for (let i = 0; i < OSD_ARROWS.length; i++) {
    if (Math.abs(b) > OSD_ARROWS[i]) n++;
  }
  const e = elCue || 'F';
  const signStr = (b >= 0 ? '+' : '-') + Math.round(Math.abs(b));
  if (n === 0) {
    return `ON ${signStr}      ${e}`;
  }
  const left = b < 0 ? '<'.repeat(n).padEnd(4, ' ') : '    ';
  const right = b > 0 ? '>'.repeat(n).padEnd(4, ' ') : '    ';
  return `${left} ${signStr.padStart(4, ' ')} ${right} ${e}`;
}

function computeCalSeries(frames, cOffsetDb) {
  const cal4 = prepareCal4(OUTDOOR_CAL_AZ || MODEL_CAL_AZ);
  const elCal = prepareElCal(OUTDOOR_CAL_EL || MODEL_CAL_EL);
  const edge = Math.max(Math.abs(cal4.ang[0]), Math.abs(cal4.ang[cal4.ang.length - 1])) + 5;
  // At 10.4 Hz (stride 2), streak=2 matches ~190 ms (~3 bursts at 20.8 Hz)
  const ACQ_STREAK = 2, SL_STREAK = 2;

  let hasLock = false, badFit = 0, goodFit = 0, prevAcqAng = null;
  let brgs = [], els = [], lastSh = null, lastEl = null, lastElCue = null;
  let lastBanner = 1; // 1=SIDE, 2=UP, 3=WEAK

  const out = new Array(frames.length);
  for (let i = 0; i < frames.length; i++) {
    const f = frames[i];
    const sl = f[8], sc = f[9], sr = f[10];
    const snrBest = Math.max(sl, sc, sr);
    const d_rc = f[12] - cOffsetDb;
    const d_lc = f[13] - cOffsetDb;
    const d_el_raw = f[14];
    const origSt = f[19];

    if (snrBest < LOCK_SNR_DB) {
      hasLock = false; badFit = 0; goodFit = 0; prevAcqAng = null;
      brgs = []; els = []; lastSh = null; lastEl = null; lastElCue = null;
      lastBanner = 3;
      out[i] = { st: 3, bnr: 3, az: null, el: null, elPolled: false, res: f[17], cue: null };
      continue;
    }

    const r4 = angleFrom4Ant(cal4, d_rc, d_lc, sr, sl, sc);
    const angVal = r4.angle !== null ? r4.angle : (r4.side === 'R' ? edge : -edge);

    let locked = false, coast = false, acq = false;
    if (!hasLock) {
      const ok = acquireFitOk(r4.angle, r4.res, snrBest, d_rc, d_lc);
      if (ok && goodFit > 0 && prevAcqAng !== null && Math.abs(r4.angle - prevAcqAng) > ACQUIRE_MAX_JUMP_DEG) {
        goodFit = 0;
      }
      if (ok) {
        badFit = 0; goodFit++; prevAcqAng = r4.angle;
        if (goodFit >= ACQ_STREAK) {
          hasLock = true; locked = true;
        } else {
          acq = true;
        }
      } else {
        badFit++; goodFit = 0; prevAcqAng = null;
        lastBanner = (origSt === 2) ? 2 : 1; // preserve UP if Pi probed overhead
      }
    } else {
      if (r4.res > sidelobeResThr(snrBest)) {
        badFit++; goodFit = 0;
        if (badFit >= SL_STREAK) {
          hasLock = false; badFit = 0;
          lastBanner = (origSt === 2) ? 2 : 1;
        } else {
          locked = true; coast = true;
        }
      } else {
        badFit = 0; goodFit++; locked = true;
      }
    }

    if (!locked) {
      brgs = []; els = []; lastSh = null; lastEl = null; lastElCue = null;
      out[i] = {
        st: acq ? 5 : lastBanner,
        bnr: lastBanner,
        az: null, el: null, elPolled: false, res: r4.res, cue: null
      };
      continue;
    }

    if (coast) {
      out[i] = {
        st: 4, bnr: 0,
        az: lastSh, el: lastEl, elPolled: false, res: r4.res, cue: lastElCue
      };
      continue;
    }

    brgs.push(angVal);
    if (brgs.length > 3) brgs.shift();
    lastSh = medianOf(brgs);

    let elPolled = false;
    if (d_el_raw !== null) {
      elPolled = true;
      const eMeas = angleFromEl(elCal, d_el_raw - cOffsetDb);
      if (Math.abs(lastSh) <= 25.0 || lastEl === null) {
        els.push(eMeas);
        if (els.length > 3) els.shift();
        lastEl = medianOf(els);
      }
    }
    if (lastEl !== null) lastElCue = elLetter(lastEl, lastElCue);
    lastBanner = 0;
    out[i] = {
      st: 0, bnr: 0,
      az: lastSh, el: lastEl, elPolled, res: r4.res, cue: lastElCue
    };
  }
  return out;
}

function computeLiveCues(frames) {
  let prev = null;
  const cues = new Array(frames.length);
  for (let i = 0; i < frames.length; i++) {
    const f = frames[i];
    if (f[15] === null) { prev = null; cues[i] = null; }
    else { prev = elLetter(f[16], prev); cues[i] = prev; }
  }
  return cues;
}

function computeSummaryStats(frames, calSeries) {
  const liveAzErr = [], liveElErr = [], liveRes = [];
  const calAzErr = [], calElErr = [], calRes = [];
  let maxD = 0;
  for (let i = 0; i < frames.length; i++) if (frames[i][3] > maxD) maxD = frames[i][3];
  const minDist = maxD >= 35.0 ? 30.0 : 5.0;
  let nFront = 0, liveLock = 0, calLock = 0;
  for (let i = 0; i < frames.length; i++) {
    const f = frames[i], c = calSeries[i];
    if (Math.abs(f[6]) <= 45.0 && f[3] >= minDist) {
      nFront++;
      liveRes.push(f[17]);
      calRes.push(c.res);
      if (f[15] !== null) {
        liveLock++;
        liveAzErr.push(Math.abs(f[15] - f[6]));
        if (f[16] !== null) liveElErr.push(Math.abs(f[16] - f[7]));
      }
      if (c.az !== null) {
        calLock++;
        calAzErr.push(Math.abs(c.az - f[6]));
        if (c.el !== null && c.elPolled) calElErr.push(Math.abs(c.el - f[7]));
      }
    }
  }
  return {
    nFront,
    livePct: nFront ? (100 * liveLock / nFront) : 0,
    calPct: nFront ? (100 * calLock / nFront) : 0,
    liveAzMae: medianOf(liveAzErr),
    liveElMae: medianOf(liveElErr),
    liveResMed: medianOf(liveRes),
    calAzMae: medianOf(calAzErr),
    calElMae: medianOf(calElErr),
    calResMed: medianOf(calRes),
  };
}

// Export pure computation helpers if running in Node test harness
if (typeof module !== 'undefined' && module.exports) {
  module.exports = {
    DEFAULT_C_OFFSET_DB, MODEL_CAL_AZ, MODEL_CAL_EL, OUTDOOR_CAL_AZ, OUTDOOR_CAL_EL,
    FLIGHTS, prepareCal4, prepareElCal, angleFrom4Ant, angleFromEl,
    computeCalSeries, computeSummaryStats, formatOsdLock, elLetter,
  };
}

// =========================================================================
// 4. INTERACTIVE BROWSER UI & CANVAS ENGINE
// =========================================================================
if (typeof window !== 'undefined' && typeof document !== 'undefined') {
  const PACK_ORDER = FLIGHTS.order || Object.keys(FLIGHTS).filter(k => FLIGHTS[k] && FLIGHTS[k].frames);
  const DEFAULT_PACK = FLIGHTS.default_pack || PACK_ORDER[0];
  const CAL_D0_DB = OUTDOOR_CAL_AZ ? (OUTDOOR_CAL_AZ.d0 || 0.0) : (MODEL_CAL_AZ.d0 || 0.0);

  const state = {
    packKey: DEFAULT_PACK,
    mode: 'both',       // 'live' | 'cal' | 'both'
    cOffsetDb: OUTDOOR_CAL_AZ ? 0.0 : DEFAULT_C_OFFSET_DB,
    playing: false,
    speed: 1.0,
    playTime: (FLIGHTS[DEFAULT_PACK] && FLIGHTS[DEFAULT_PACK].hero_t) || 0.0,
    frameIdx: 0,
    showAnts: true,
    showTrail: true,
    showOsd: true,
    mapZoomRx: false,
    calSeries: [],
    liveCues: [],
    stats: null,
  };

  // DOM References
  const fpvCanvas = document.getElementById('fpv-canvas');
  const mapCanvas = document.getElementById('map-canvas');
  const tlCanvas = document.getElementById('timeline-canvas');
  const sparkCanvas = document.getElementById('spark-canvas');
  const tlTip = document.getElementById('timeline-tip');

  const hdrBadge = document.getElementById('hdr-badge');
  const hdrSubtitle = document.getElementById('hdr-subtitle');
  const packSwitcherEl = document.getElementById('pack-switcher');
  const packButtons = {};
  for (const key of PACK_ORDER) {
    const pk = FLIGHTS[key];
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'px-2.5 py-1 rounded-md font-medium transition-colors';
    b.textContent = pk.short_label || pk.name;
    b.title = pk.subtitle || pk.name;
    b.addEventListener('click', () => switchPack(key));
    packSwitcherEl.appendChild(b);
    packButtons[key] = b;
  }
  const btnModeLive = document.getElementById('btn-mode-live');
  const btnModeCal = document.getElementById('btn-mode-cal');
  const btnModeBoth = document.getElementById('btn-mode-both');
  const togAnts = document.getElementById('tog-ants');
  const togTrail = document.getElementById('tog-trail');
  const togOsd = document.getElementById('tog-osd');
  const btnRestart = document.getElementById('btn-restart');
  const btnPrev = document.getElementById('btn-prev');
  const btnPlay = document.getElementById('btn-play');
  const btnNext = document.getElementById('btn-next');
  const btnMapZoom = document.getElementById('btn-map-zoom');
  const cSlider = document.getElementById('c-offset-slider');
  const cValEl = document.getElementById('c-offset-val');
  const btnCoff0 = document.getElementById('btn-coff-0');
  const btnCoffDef = document.getElementById('btn-coff-def');
  const calTunerRow = document.getElementById('cal-tuner-row');
  const calStatsPill = document.getElementById('cal-stats-pill');
  const eventButtonsEl = document.getElementById('event-buttons');

  // Theme Palette Reader (Adapts cleanly to Antigravity Light & Dark Themes)
  let theme = {};
  function parseColorLum(str) {
    if (!str) return null;
    const s = str.trim();
    if (s.startsWith('#')) {
      let h = s.slice(1);
      if (h.length === 3) h = h[0]+h[0]+h[1]+h[1]+h[2]+h[2];
      const r = parseInt(h.slice(0, 2), 16) / 255;
      const g = parseInt(h.slice(2, 4), 16) / 255;
      const b = parseInt(h.slice(4, 6), 16) / 255;
      return 0.2126 * r + 0.7152 * g + 0.0722 * b;
    }
    const m = s.match(/rgba?\((\d+)[,\s]+(\d+)[,\s]+(\d+)/);
    if (m) return (0.2126 * +m[1] + 0.7152 * +m[2] + 0.0722 * +m[3]) / 255;
    return null;
  }

  function readTheme() {
    const cs = getComputedStyle(document.documentElement);
    const get = (v, fb) => (cs.getPropertyValue(v) || '').trim() || fb;
    const bgRaw = get('--background', '');
    const lum = parseColorLum(bgRaw);
    const isLight = document.documentElement.classList.contains('light') || (lum !== null && lum > 0.5);
    theme = {
      isLight,
      bg: bgRaw || (isLight ? '#f8fafc' : '#0f172a'),
      card: get('--card', isLight ? '#ffffff' : '#1e293b'),
      border: get('--border', isLight ? '#cbd5e1' : '#334155'),
      fg: get('--foreground', isLight ? '#0f172a' : '#f1f5f9'),
      muted: get('--muted-foreground', isLight ? '#475569' : '#94a3b8'),
      primary: get('--primary', isLight ? '#2563eb' : '#3b82f6'),
      trueCol: isLight ? '#059669' : '#10b981',
      trueGlow: isLight ? 'rgba(5,150,105,0.22)' : 'rgba(16,185,129,0.28)',
      liveCol: isLight ? '#d97706' : '#f59e0b',
      liveSoft: isLight ? 'rgba(217,119,6,0.20)' : 'rgba(245,158,11,0.24)',
      calCol: isLight ? '#0284c7' : '#22d3ee',
      calSoft: isLight ? 'rgba(2,132,199,0.18)' : 'rgba(34,211,238,0.22)',
      upCol: isLight ? '#7c3aed' : '#a78bfa',
      weakCol: isLight ? '#dc2626' : '#f87171',
      skyTop: isLight ? '#bfdbfe' : '#07111f',
      skyBot: isLight ? '#eff6ff' : '#12263f',
      gndTop: isLight ? '#d9e5d6' : '#0d1b17',
      gndBot: isLight ? '#c3d4bf' : '#060c0b',
      roadFill: isLight ? 'rgba(71,85,105,0.28)' : 'rgba(148,163,184,0.14)',
      roadEdge: isLight ? 'rgba(51,65,85,0.42)' : 'rgba(148,163,184,0.32)',
      roadDash: isLight ? 'rgba(180,83,9,0.55)' : 'rgba(250,204,21,0.45)',
      gridLine: isLight ? 'rgba(15,23,42,0.10)' : 'rgba(148,163,184,0.11)',
      horizon: isLight ? 'rgba(15,23,42,0.42)' : 'rgba(148,163,184,0.45)',
      hudBg: isLight ? 'rgba(15,23,42,0.86)' : 'rgba(2,6,23,0.80)',
      hudBorder: isLight ? 'rgba(148,163,184,0.35)' : 'rgba(148,163,184,0.26)',
      hudText: '#f8fafc',
      mapBg: isLight ? '#f1f5f9' : '#090f1a',
      mapSector45: isLight ? 'rgba(2,132,199,0.08)' : 'rgba(34,211,238,0.08)',
      mapSector30: isLight ? 'rgba(2,132,199,0.09)' : 'rgba(34,211,238,0.09)',
    };
    // Keep DOM legend dots & SNR bars 100% color-matched to canvas palette
    document.getElementById('dot-true').style.background = theme.trueCol;
    document.getElementById('dot-live').style.background = theme.liveCol;
    document.getElementById('dot-cal').style.borderColor = theme.calCol;
    document.getElementById('sw-lock').style.background = theme.trueCol;
    document.getElementById('sw-side').style.background = theme.liveCol;
    document.getElementById('sw-up').style.background = theme.upCol;
    document.getElementById('sw-weak').style.background = theme.weakCol;
    document.getElementById('bar-l').style.background = theme.calCol;
    document.getElementById('bar-c').style.background = theme.trueCol;
    document.getElementById('bar-r').style.background = theme.liveCol;
    document.getElementById('bar-u').style.background = theme.upCol;
    document.querySelectorAll('.snr-thr').forEach(el => { el.style.background = theme.weakCol; });
  }

  function currentPack() { return FLIGHTS[state.packKey]; }
  function currentFrames() { return currentPack().frames; }

  function findFrameIndexForTime(frames, t) {
    let lo = 0, hi = frames.length - 1;
    if (t <= frames[0][0]) return 0;
    if (t >= frames[hi][0]) return hi;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (frames[mid][0] <= t) lo = mid; else hi = mid;
    }
    return lo;
  }

  function wrapDeltaDeg(a, b) {
    let d = (b - a + 180) % 360;
    if (d < 0) d += 360;
    return d - 180;
  }

  // Smooth 60 fps interpolation of TRUE drone position during continuous playback
  function getInterpTrue() {
    const frames = currentFrames();
    const i = state.frameIdx;
    const f0 = frames[i];
    if (i >= frames.length - 1 || !state.playing) {
      return {
        t: f0[0], e: f0[1], n: f0[2], d: f0[3], h: f0[4], v: f0[5],
        az: f0[6], el: f0[7], ip: f0[21], ir: f0[22]
      };
    }
    const f1 = frames[i + 1];
    const dt = Math.max(f1[0] - f0[0], 1e-6);
    const alpha = clamp((state.playTime - f0[0]) / dt, 0, 1);
    const daz = wrapDeltaDeg(f0[6], f1[6]);
    let az = f0[6] + alpha * daz;
    if (az > 180) az -= 360;
    if (az < -180) az += 360;
    return {
      t: f0[0] + alpha * (f1[0] - f0[0]),
      e: f0[1] + alpha * (f1[1] - f0[1]),
      n: f0[2] + alpha * (f1[2] - f0[2]),
      d: f0[3] + alpha * (f1[3] - f0[3]),
      h: f0[4] + alpha * (f1[4] - f0[4]),
      v: f0[5] + alpha * (f1[5] - f0[5]),
      az,
      el: f0[7] + alpha * (f1[7] - f0[7]),
      ip: f0[21] + alpha * (f1[21] - f0[21]),
      ir: f0[22] + alpha * (f1[22] - f0[22]),
    };
  }

  function recomputePack() {
    const frames = currentFrames();
    state.liveCues = computeLiveCues(frames);
    state.calSeries = computeCalSeries(frames, state.cOffsetDb);
    state.stats = computeSummaryStats(frames, state.calSeries);
    updateSummaryUI();
  }

  function setSegActive(el, active) {
    el.className = active
      ? 'px-2.5 py-1 rounded-md font-semibold transition-colors bg-[var(--primary)] text-[var(--primary-foreground)]'
      : 'px-2.5 py-1 rounded-md font-medium transition-colors text-[var(--muted-foreground)] hover:text-[var(--foreground)]';
  }
  function setChipActive(el, active) {
    el.className = active
      ? 'px-2 py-0.5 rounded-md border text-xs font-medium transition-colors bg-[var(--secondary)] text-[var(--secondary-foreground)] border-[var(--primary)]'
      : 'px-2 py-0.5 rounded-md border text-xs font-medium transition-colors bg-[var(--background)] text-[var(--muted-foreground)] border-[var(--border)] hover:text-[var(--foreground)]';
  }

  function updateControlsUI() {
    const pk = currentPack();
    for (const key of PACK_ORDER) {
      setSegActive(packButtons[key], state.packKey === key);
    }
    if (hdrBadge) hdrBadge.textContent = `5658 MHz R1 · ${pk.date || '2026-12-06'}`;
    if (hdrSubtitle) hdrSubtitle.textContent = pk.subtitle || '';
    setSegActive(btnModeLive, state.mode === 'live');
    setSegActive(btnModeCal, state.mode === 'cal');
    setSegActive(btnModeBoth, state.mode === 'both');
    setChipActive(togAnts, state.showAnts);
    setChipActive(togTrail, state.showTrail);
    setChipActive(togOsd, state.showOsd);

    document.getElementById('leg-live').style.display = state.mode === 'cal' ? 'none' : 'inline-flex';
    document.getElementById('leg-cal').style.display = state.mode === 'live' ? 'none' : 'inline-flex';
    const trimStr = Math.abs(state.cOffsetDb) < 0.05
      ? ''
      : ` ${state.cOffsetDb >= 0 ? '+' : ''}${state.cOffsetDb.toFixed(1)} dB`;
    const calName = OUTDOOR_CAL_AZ
      ? `REC Cal (1206 Az + 1205 El${trimStr})`
      : `REC Cal (${state.cOffsetDb >= 0 ? '+' : ''}${state.cOffsetDb.toFixed(1)} dB)`;
    document.getElementById('leg-cal-label').textContent = calName;
    document.getElementById('c-offset-label').textContent = OUTDOOR_CAL_AZ
      ? 'C-Port Trim (1206 Az + 1205 El)'
      : 'C-Port Offset Compensation';
    btnCoff0.textContent = OUTDOOR_CAL_AZ ? '0.0 dB Fit' : '0.0 dB';
    btnCoffDef.textContent = OUTDOOR_CAL_AZ ? '+3.5 dB (6 Dec)' : `+${DEFAULT_C_OFFSET_DB.toFixed(1)} dB Field`;

    calTunerRow.style.display = state.mode === 'live' ? 'none' : 'flex';
    cSlider.value = state.cOffsetDb.toFixed(1);
    cValEl.textContent = `${state.cOffsetDb >= 0 ? '+' : ''}${state.cOffsetDb.toFixed(1)} dB`;

    btnPlay.textContent = state.playing ? '❚❚ Pause' : '▶ Play';
    btnMapZoom.textContent = state.mapZoomRx ? 'View: RX Zoom (250m)' : 'View: Full Track';

    document.querySelectorAll('.speed-btn').forEach(b => {
      const sp = parseFloat(b.dataset.speed);
      b.className = sp === state.speed
        ? 'speed-btn px-2 py-1 rounded-md font-semibold transition-colors bg-[var(--primary)] text-[var(--primary-foreground)]'
        : 'speed-btn px-2 py-1 rounded-md transition-colors text-[var(--muted-foreground)] hover:text-[var(--foreground)]';
    });
  }

  function buildEventButtons() {
    eventButtonsEl.innerHTML = '';
    for (const ev of (currentPack().events || [])) {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'px-2 py-0.5 rounded-md border border-[var(--border)] bg-[var(--background)] hover:bg-[var(--accent)] text-xs text-[var(--foreground)] transition-colors';
      b.textContent = `${ev.label} (${ev.t.toFixed(ev.t === 0 ? 0 : 1)}s)`;
      b.addEventListener('click', () => { seekToTime(ev.t); });
      eventButtonsEl.appendChild(b);
    }
  }

  function updateSummaryUI() {
    const s = state.stats;
    if (!s) return;
    const fmt = (v) => v === null ? '—' : `${v.toFixed(1)}°`;
    document.getElementById('sum-live').textContent =
      `Lock ${s.livePct.toFixed(0)}% · Az ${fmt(s.liveAzMae)} · El ${fmt(s.liveElMae)}`;
    document.getElementById('sum-cal').textContent =
      `Lock ${s.calPct.toFixed(0)}% · Az ${fmt(s.calAzMae)} · El ${fmt(s.calElMae)}`;
    calStatsPill.textContent =
      `Front Lock: ${s.livePct.toFixed(0)}% → ${s.calPct.toFixed(0)}% · Med res ${s.liveResMed !== null ? s.liveResMed.toFixed(2) : '—'} → ${s.calResMed !== null ? s.calResMed.toFixed(2) : '—'} dB`;
  }

  function fmtClock(sec) {
    const m = Math.floor(sec / 60);
    const s = sec - m * 60;
    return `${String(m).padStart(2, '0')}:${s < 10 ? '0' : ''}${s.toFixed(1)}`;
  }

  function fmtSigned(v, dec = 1, unit = '°') {
    if (v === null || v === undefined || !Number.isFinite(v)) return '—';
    return `${v >= 0 ? '+' : ''}${v.toFixed(dec)}${unit}`;
  }

  function prepCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(10, Math.round(rect.width));
    const h = Math.max(10, Math.round(rect.height));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const bw = Math.round(w * dpr), bh = Math.round(h * dpr);
    if (canvas.width !== bw || canvas.height !== bh) {
      canvas.width = bw;
      canvas.height = bh;
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w, h };
  }

  function roundRect(ctx, x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  }

  // =========================================================================
  // 5. MAIN FPV GOGGLES VIEWPORT RENDERER (110 deg H x 70 deg V FOV)
  // =========================================================================
  const FOV_H_HALF = 55.0; // +-55 deg horizontal
  const FOV_V_HALF = 35.0; // +-35 deg vertical

  function drawFpv() {
    const { ctx, w, h } = prepCanvas(fpvCanvas);
    const frames = currentFrames();
    const idx = state.frameIdx;
    const f = frames[idx];
    const cal = state.calSeries[idx];
    const tr = getInterpTrue();

    const cx = w * 0.5, cy = h * 0.5;
    const pxPerDegX = (w * 0.5) / FOV_H_HALF;
    const pxPerDegY = (h * 0.5) / FOV_V_HALF;

    // Canonical mapping: az + = LEFT of screen, az - = RIGHT of screen; el + = UP
    const boreToScreen = (azDeg, elDeg) => ({
      x: cx + (-azDeg) * pxPerDegX,
      y: cy - elDeg * pxPerDegY,
    });

    // World ground point (fwd along road, right of road, z rel to helmet eye -1.6m) -> screen
    const rollRad = tr.ir * Math.PI / 180;
    const cosR = Math.cos(rollRad), sinR = Math.sin(rollRad);
    const groundToScreen = (fwd, right, z = -1.6) => {
      if (fwd <= 1.5) return null;
      const dist = Math.hypot(fwd, right);
      const dx = Math.atan2(right, fwd) * 180 / Math.PI; // + = right
      const elHor = Math.atan2(z, dist) * 180 / Math.PI;
      const dy = elHor - tr.ip;
      const rx = dx * cosR - dy * sinR;
      const ry = dx * sinR + dy * cosR;
      return { x: cx + rx * pxPerDegX, y: cy - ry * pxPerDegY };
    };

    const horYAtX = (sx) => {
      const dx = (sx - cx) / pxPerDegX;
      const ry = dx * Math.tan(rollRad) - tr.ip;
      return cy - ry * pxPerDegY;
    };
    const hyL = horYAtX(0), hyR = horYAtX(w);

    // 1. Sky & Ground Gradients (tilted by live imu_p & imu_r)
    const skyGrad = ctx.createLinearGradient(0, 0, 0, Math.max(hyL, hyR));
    skyGrad.addColorStop(0, theme.skyTop);
    skyGrad.addColorStop(1, theme.skyBot);
    ctx.fillStyle = skyGrad;
    ctx.fillRect(0, 0, w, h);

    ctx.save();
    ctx.beginPath();
    ctx.moveTo(0, hyL);
    ctx.lineTo(w, hyR);
    ctx.lineTo(w, h);
    ctx.lineTo(0, h);
    ctx.closePath();
    const gndGrad = ctx.createLinearGradient(0, Math.min(hyL, hyR), 0, h);
    gndGrad.addColorStop(0, theme.gndTop);
    gndGrad.addColorStop(1, theme.gndBot);
    ctx.fillStyle = gndGrad;
    ctx.fill();
    ctx.clip();

    // 2. Receding Ground Perspective Grid & SE Field Road (141.5 deg TN)
    ctx.strokeStyle = theme.gridLine;
    ctx.lineWidth = 1;
    for (const lat of [-200, -100, -50, 50, 100, 200]) {
      ctx.beginPath();
      let started = false;
      for (const fwd of [12, 25, 50, 100, 250, 500, 1000, 1500]) {
        const p = groundToScreen(fwd, lat);
        if (!p) continue;
        if (!started) { ctx.moveTo(p.x, p.y); started = true; }
        else ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();
    }
    for (const rng of [50, 100, 250, 500, 1000]) {
      ctx.beginPath();
      let started = false;
      for (let a = -58; a <= 58; a += 4) {
        const ar = a * Math.PI / 180;
        const p = groundToScreen(rng * Math.cos(ar), rng * Math.sin(ar));
        if (!p) continue;
        if (!started) { ctx.moveTo(p.x, p.y); started = true; }
        else ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();
    }

    // Optional SE Field Road polygon (only drawn for flights with road_brg_tn)
    const pk = currentPack();
    const boreBrg = ((pk.bore_brg_tn || 0) + (f[24] || 0) + 360) % 360;
    if (pk.road_brg_tn !== null && pk.road_brg_tn !== undefined) {
      const roadAzOffsetDeg = (pk.bore_brg_tn || 0) - pk.road_brg_tn;
      const roadSteps = [10, 20, 40, 80, 160, 320, 650, 1300];
      const roadRightTan = -Math.tan(roadAzOffsetDeg * Math.PI / 180);
      const leftEdge = [], rightEdge = [];
      for (const fwd of roadSteps) {
        const rCtr = fwd * roadRightTan;
        const pL = groundToScreen(fwd, rCtr - 3.5);
        const pR = groundToScreen(fwd, rCtr + 3.5);
        if (pL && pR) { leftEdge.push(pL); rightEdge.push(pR); }
      }
      if (leftEdge.length >= 2) {
        ctx.beginPath();
        ctx.moveTo(leftEdge[0].x, leftEdge[0].y);
        for (let i = 1; i < leftEdge.length; i++) ctx.lineTo(leftEdge[i].x, leftEdge[i].y);
        for (let i = rightEdge.length - 1; i >= 0; i--) ctx.lineTo(rightEdge[i].x, rightEdge[i].y);
        ctx.closePath();
        ctx.fillStyle = theme.roadFill;
        ctx.fill();
        ctx.strokeStyle = theme.roadEdge;
        ctx.lineWidth = 1.2;
        ctx.stroke();

        ctx.beginPath();
        ctx.setLineDash([5, 6]);
        ctx.strokeStyle = theme.roadDash;
        ctx.lineWidth = 1.2;
        for (let i = 0; i < roadSteps.length; i++) {
          const pc = groundToScreen(roadSteps[i], roadSteps[i] * roadRightTan);
          if (!pc) continue;
          if (i === 0) ctx.moveTo(pc.x, pc.y); else ctx.lineTo(pc.x, pc.y);
        }
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Range labels along right shoulder of field road
      ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillStyle = theme.muted;
      ctx.textAlign = 'left';
      for (const rng of [50, 100, 250, 500, 1000]) {
        const p = groundToScreen(rng, rng * roadRightTan + 10 + rng * 0.03);
        if (p && p.y < h - 18 && p.y > Math.min(hyL, hyR) + 4) {
          ctx.fillText(rng >= 1000 ? '1.0 km' : `${rng}m`, p.x, p.y);
        }
      }
    }
    ctx.restore();

    // Horizon Line
    ctx.beginPath();
    ctx.moveTo(0, hyL);
    ctx.lineTo(w, hyR);
    ctx.strokeStyle = theme.horizon;
    ctx.lineWidth = 1.3;
    ctx.stroke();

    // 3. Subtle Angular Reticle Grid & Scales
    ctx.strokeStyle = theme.gridLine;
    ctx.lineWidth = 1;
    for (const az of [-45, -30, -15, 0, 15, 30, 45]) {
      const p = boreToScreen(az, 0);
      ctx.beginPath(); ctx.moveTo(p.x, 22); ctx.lineTo(p.x, h - 22); ctx.stroke();
    }
    for (const el of [-20, -10, 0, 10, 20, 30]) {
      const p = boreToScreen(0, el);
      ctx.beginPath(); ctx.moveTo(34, p.y); ctx.lineTo(w - 34, p.y); ctx.stroke();
    }

    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillStyle = theme.muted;
    ctx.textAlign = 'center';
    for (const az of [-45, -30, -15, 0, 15, 30, 45]) {
      const p = boreToScreen(az, 0);
      const disp = -az; // OSD convention: + = right, - = left
      const lbl = disp === 0 ? `0° (${boreBrg.toFixed(0)}°TN)` : `${disp > 0 ? '+' : ''}${disp}°`;
      ctx.fillText(lbl, p.x, h - 7);
    }
    ctx.textAlign = 'left';
    for (const el of [-20, -10, 0, 10, 20, 30]) {
      const p = boreToScreen(0, el);
      ctx.fillText(`${el > 0 ? '+' : ''}${el}°`, 6, p.y + 4);
    }
    // Corner left/right orientation labels
    ctx.fillText('◀ LEFT (+az)', 8, 18);
    ctx.textAlign = 'right';
    ctx.fillText('RIGHT (-az) ▶', w - 8, 18);

    // 4. Toggleable 4-Antenna Boresight Circles (L/C/R/U) + +-45 deg Main Lobe
    if (state.showAnts) {
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = theme.isLight ? 'rgba(15,23,42,0.28)' : 'rgba(148,163,184,0.30)';
      ctx.lineWidth = 1.2;
      for (const azEdge of [45, -45]) {
        const pe = boreToScreen(azEdge, 0);
        ctx.beginPath(); ctx.moveTo(pe.x, 26); ctx.lineTo(pe.x, h - 24); ctx.stroke();
      }
      ctx.setLineDash([]);
      ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillStyle = theme.muted;
      ctx.textAlign = 'left';
      ctx.fillText('◀ ±45° LOBE', boreToScreen(45, 0).x + 5, 38);
      ctx.textAlign = 'right';
      ctx.fillText('±45° LOBE ▶', boreToScreen(-45, 0).x - 5, 38);

      const ants = [
        { name: 'L', az: +30, el: 0, snr: f[8], col: theme.calCol },
        { name: 'C', az: 0, el: 0, snr: f[9], col: theme.trueCol },
        { name: 'R', az: -30, el: 0, snr: f[10], col: theme.liveCol },
        { name: 'U', az: 0, el: +25, snr: f[11], col: theme.upCol },
      ];
      const rxBeam = 14 * pxPerDegX;
      const ryBeam = 14 * pxPerDegY;
      for (const a of ants) {
        const p = boreToScreen(a.az, a.el);
        const norm = a.snr !== null ? clamp(a.snr / 40, 0, 1) : 0;
        ctx.beginPath();
        ctx.ellipse(p.x, p.y, rxBeam, ryBeam, 0, 0, Math.PI * 2);
        ctx.save();
        ctx.globalAlpha = 0.04 + norm * 0.14;
        ctx.fillStyle = a.col;
        ctx.fill();
        ctx.globalAlpha = 0.28 + norm * 0.52;
        ctx.strokeStyle = a.col;
        ctx.lineWidth = 1.1 + norm * 1.1;
        ctx.setLineDash([4, 4]);
        ctx.stroke();
        ctx.restore();

        ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.fillStyle = a.col;
        ctx.textAlign = 'center';
        ctx.globalAlpha = 0.88;
        ctx.fillText(
          a.snr !== null ? `${a.name} ${a.snr.toFixed(0)}dB` : `${a.name} —`,
          p.x, p.y - ryBeam - 4
        );
        ctx.globalAlpha = 1;
      }
      ctx.restore();
    }

    // Center boresight subtle pip
    ctx.strokeStyle = theme.muted;
    ctx.globalAlpha = 0.45;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - 7, cy); ctx.lineTo(cx + 7, cy);
    ctx.moveTo(cx, cy - 7); ctx.lineTo(cx, cy + 7);
    ctx.stroke();
    ctx.globalAlpha = 1;

    // 5. 3D Perspective Trailing Path (last ~8 s = 80 frames)
    if (state.showTrail) {
      const tailLen = 80;
      const iStart = Math.max(0, idx - tailLen);
      for (let i = iStart + 1; i <= idx; i++) {
        const a0 = frames[i - 1], a1 = frames[i];
        if (Math.abs(a0[6]) > 85 || Math.abs(a1[6]) > 85 || Math.abs(a1[6] - a0[6]) > 45) continue;
        const p0 = boreToScreen(a0[6], a0[7]);
        const p1 = boreToScreen(a1[6], a1[7]);
        const frac = (i - iStart) / Math.max(idx - iStart, 1);
        ctx.beginPath();
        ctx.moveTo(p0.x, p0.y);
        ctx.lineTo(p1.x, p1.y);
        ctx.strokeStyle = theme.trueCol;
        ctx.globalAlpha = 0.10 + frac * 0.65;
        ctx.lineWidth = 1.2 + frac * 1.8;
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
    }

    // 6. TRUE Drone Reticle + Altitude Drop-Line + Floating Tag (or OFF-FOV badge)
    const inFov = Math.abs(tr.az) <= FOV_H_HALF && Math.abs(tr.el) <= FOV_V_HALF;
    const pTrue = boreToScreen(tr.az, tr.el);

    if (inFov) {
      if (tr.d > 3) {
        const elGnd = Math.atan2(-1.6, tr.d) * 180 / Math.PI - tr.ip + (-tr.az) * Math.tan(rollRad);
        const pGnd = boreToScreen(tr.az, elGnd);
        if (pGnd.y > pTrue.y + 6) {
          ctx.save();
          ctx.setLineDash([3, 4]);
          ctx.strokeStyle = theme.trueCol;
          ctx.globalAlpha = 0.50;
          ctx.lineWidth = 1.2;
          ctx.beginPath();
          ctx.moveTo(pTrue.x, pTrue.y + 11);
          ctx.lineTo(pGnd.x, Math.min(pGnd.y, h - 16));
          ctx.stroke();
          ctx.setLineDash([]);
          if (pGnd.y < h - 14) {
            ctx.fillStyle = theme.trueCol;
            ctx.globalAlpha = 0.65;
            ctx.beginPath();
            ctx.moveTo(pGnd.x, pGnd.y - 4);
            ctx.lineTo(pGnd.x + 6, pGnd.y);
            ctx.lineTo(pGnd.x, pGnd.y + 4);
            ctx.lineTo(pGnd.x - 6, pGnd.y);
            ctx.closePath();
            ctx.fill();
          }
          ctx.restore();
        }
      }

      // Bright emerald quadcopter reticle
      ctx.save();
      ctx.beginPath();
      ctx.arc(pTrue.x, pTrue.y, 17, 0, Math.PI * 2);
      ctx.fillStyle = theme.trueGlow;
      ctx.fill();

      ctx.strokeStyle = theme.trueCol;
      ctx.lineWidth = 2.0;
      const arm = 8;
      ctx.beginPath();
      ctx.moveTo(pTrue.x - arm, pTrue.y - arm); ctx.lineTo(pTrue.x + arm, pTrue.y + arm);
      ctx.moveTo(pTrue.x + arm, pTrue.y - arm); ctx.lineTo(pTrue.x - arm, pTrue.y + arm);
      ctx.stroke();
      for (const [ox, oy] of [[-arm, -arm], [arm, -arm], [-arm, arm], [arm, arm]]) {
        ctx.beginPath();
        ctx.arc(pTrue.x + ox, pTrue.y + oy, 3.2, 0, Math.PI * 2);
        ctx.stroke();
      }
      const br = 15, bl = 5;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(pTrue.x - br, pTrue.y - br + bl); ctx.lineTo(pTrue.x - br, pTrue.y - br); ctx.lineTo(pTrue.x - br + bl, pTrue.y - br);
      ctx.moveTo(pTrue.x + br - bl, pTrue.y - br); ctx.lineTo(pTrue.x + br, pTrue.y - br); ctx.lineTo(pTrue.x + br, pTrue.y - br + bl);
      ctx.moveTo(pTrue.x - br, pTrue.y + br - bl); ctx.lineTo(pTrue.x - br, pTrue.y + br); ctx.lineTo(pTrue.x - br + bl, pTrue.y + br);
      ctx.moveTo(pTrue.x + br - bl, pTrue.y + br); ctx.lineTo(pTrue.x + br, pTrue.y + br); ctx.lineTo(pTrue.x + br, pTrue.y + br - bl);
      ctx.stroke();
      ctx.restore();

      const tagText = `${Math.round(tr.d)}m | ${tr.h.toFixed(0)}m alt | ${tr.v.toFixed(1)}m/s`;
      ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
      const tw = ctx.measureText(tagText).width + 12;
      const th = 20;
      let tx = pTrue.x + 20;
      let ty = pTrue.y - 24;
      if (tx + tw > w - 10) tx = pTrue.x - tw - 20;
      if (ty < 56) ty = pTrue.y + 18;
      ctx.save();
      ctx.fillStyle = theme.hudBg;
      ctx.strokeStyle = theme.trueCol;
      ctx.lineWidth = 1.1;
      roundRect(ctx, tx, ty, tw, th, 5);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = theme.hudText;
      ctx.textAlign = 'left';
      ctx.fillText(tagText, tx + 6, ty + 13.5);
      ctx.restore();
    } else {
      const behind = Math.abs(tr.az) > 90;
      const onLeft = tr.az > 0;
      const ex = onLeft ? 10 : w - 10;
      const ey = clamp(pTrue.y, 76, h - 42);
      const arrowL = onLeft ? '◀ ' : '';
      const arrowR = onLeft ? '' : ' ▶';
      const statusLbl = behind ? 'BEHIND' : 'OFF-FOV';
      const txt = `${arrowL}TRUE ${statusLbl} · ${tr.az >= 0 ? 'L' : 'R'}${Math.abs(tr.az).toFixed(0)}° · ${Math.round(tr.d)}m${arrowR}`;
      ctx.save();
      ctx.font = '600 12px ui-monospace, SFMono-Regular, Menlo, monospace';
      const tw = ctx.measureText(txt).width + 16;
      const bx = onLeft ? ex : ex - tw;
      ctx.fillStyle = theme.hudBg;
      ctx.strokeStyle = theme.trueCol;
      ctx.lineWidth = 1.5;
      roundRect(ctx, bx, ey - 13, tw, 26, 6);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = theme.trueCol;
      ctx.textAlign = 'left';
      ctx.fillText(txt, bx + 8, ey + 4);
      ctx.restore();
    }

    function drawErrorLink(pEst, color, dAz, dEl, offsetY) {
      if (!inFov) return;
      const distPx = Math.hypot(pEst.x - pTrue.x, pEst.y - pTrue.y);
      if (distPx < 4) return;
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = color;
      ctx.globalAlpha = 0.85;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(pTrue.x, pTrue.y);
      ctx.lineTo(pEst.x, pEst.y);
      ctx.stroke();
      ctx.setLineDash([]);
      if (distPx >= 24) {
        const mx = 0.5 * (pTrue.x + pEst.x);
        const my = 0.5 * (pTrue.y + pEst.y) + offsetY;
        const lbl = dEl !== null
          ? `Δ${dAz >= 0 ? '+' : ''}${dAz.toFixed(1)}° / ${dEl >= 0 ? '+' : ''}${dEl.toFixed(1)}°`
          : `Δaz ${dAz >= 0 ? '+' : ''}${dAz.toFixed(1)}°`;
        ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
        const lw = ctx.measureText(lbl).width + 8;
        ctx.fillStyle = theme.hudBg;
        roundRect(ctx, mx - lw * 0.5, my - 9, lw, 17, 4);
        ctx.fill();
        ctx.fillStyle = color;
        ctx.textAlign = 'center';
        ctx.fillText(lbl, mx, my + 3);
      }
      ctx.restore();
    }

    // 7. ALGO Estimate Markers (Live Model Diamond & Outdoor Cal Crosshair)
    const showLive = state.mode === 'live' || state.mode === 'both';
    const showCal = state.mode === 'cal' || state.mode === 'both';

    if (showLive && f[15] !== null) {
      const estAz = f[15], estEl = f[16] !== null ? f[16] : 0;
      const pL = boreToScreen(estAz, estEl);
      drawErrorLink(pL, theme.liveCol, estAz - tr.az, f[16] !== null ? estEl - tr.el : null, -10);

      ctx.save();
      ctx.fillStyle = theme.liveSoft;
      ctx.strokeStyle = theme.liveCol;
      ctx.lineWidth = 2.2;
      const r = 12;
      ctx.beginPath();
      ctx.moveTo(pL.x, pL.y - r);
      ctx.lineTo(pL.x + r, pL.y);
      ctx.lineTo(pL.x, pL.y + r);
      ctx.lineTo(pL.x - r, pL.y);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(pL.x, pL.y, 2.5, 0, Math.PI * 2);
      ctx.fillStyle = theme.liveCol;
      ctx.fill();
      ctx.restore();
    }

    if (showCal && cal.az !== null) {
      const estAz = cal.az;
      const hasEl = cal.el !== null;
      const estEl = hasEl ? cal.el : 0;
      const pC = boreToScreen(estAz, estEl);

      if (!cal.elPolled) {
        ctx.save();
        ctx.setLineDash([4, 5]);
        ctx.strokeStyle = theme.calCol;
        ctx.globalAlpha = 0.55;
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.moveTo(pC.x, 56);
        ctx.lineTo(pC.x, h - 26);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
        const note = hasEl ? 'AZ RECOVERED (EL held)' : 'AZ RECOVERED (U unpolled)';
        const nw = ctx.measureText(note).width + 10;
        const nx = clamp(pC.x - nw * 0.5, 8, w - nw - 8);
        ctx.fillStyle = theme.hudBg;
        roundRect(ctx, nx, h - 46, nw, 18, 4);
        ctx.fill();
        ctx.fillStyle = theme.calCol;
        ctx.textAlign = 'left';
        ctx.fillText(note, nx + 5, h - 33);
        ctx.restore();
      }

      drawErrorLink(pC, theme.calCol, estAz - tr.az, (hasEl && cal.elPolled) ? estEl - tr.el : null, +12);

      ctx.save();
      ctx.strokeStyle = theme.calCol;
      ctx.lineWidth = 2.2;
      const outer = 16, gap = 5;
      ctx.beginPath();
      ctx.moveTo(pC.x - outer, pC.y); ctx.lineTo(pC.x - gap, pC.y);
      ctx.moveTo(pC.x + gap, pC.y); ctx.lineTo(pC.x + outer, pC.y);
      ctx.moveTo(pC.x, pC.y - outer); ctx.lineTo(pC.x, pC.y - gap);
      ctx.moveTo(pC.x, pC.y + gap); ctx.lineTo(pC.x, pC.y + outer);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(pC.x, pC.y, 10, 0, Math.PI * 2);
      ctx.lineWidth = 1.4;
      ctx.fillStyle = theme.calSoft;
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 8. Authentic FPV Goggles OSD Strip (Top Row 1 + Row 2 LL CC RR)
    if (state.showOsd) {
      const bannerName = (bnr) => bnr === 2 ? 'UP   F 5658' : (bnr === 1 ? 'SIDE F 5658' : 'WEAK F 5658');
      const bannerCol = (bnr) => bnr === 2 ? theme.upCol : (bnr === 1 ? theme.liveCol : theme.weakCol);

      const liveText = f[15] !== null ? formatOsdLock(f[15], state.liveCues[idx]) : bannerName(f[20]);
      const liveColor = f[15] !== null ? theme.liveCol : bannerCol(f[20]);
      const calText = cal.az !== null ? formatOsdLock(cal.az, cal.cue || 'F') : bannerName(cal.bnr);
      const calColor = cal.az !== null ? theme.calCol : bannerCol(cal.bnr);

      const lv = (v) => String(Math.round(clamp(v, 0, 99))).padStart(2, ' ');
      const d0Use = (state.mode === 'cal') ? CAL_D0_DB : 0.0;
      const row2 = `${lv(f[8] + d0Use * 0.5)} ${lv(f[9])} ${lv(f[10] - d0Use * 0.5)}`;

      ctx.save();
      if (state.mode === 'both') {
        const boxW = Math.min(w - 24, 420);
        const bx = cx - boxW * 0.5, by = 8;
        ctx.fillStyle = theme.hudBg;
        ctx.strokeStyle = theme.hudBorder;
        ctx.lineWidth = 1;
        roundRect(ctx, bx, by, boxW, 44, 8);
        ctx.fill();
        ctx.stroke();

        ctx.beginPath();
        ctx.moveTo(cx, by + 5); ctx.lineTo(cx, by + 26);
        ctx.strokeStyle = theme.hudBorder;
        ctx.stroke();

        ctx.font = '700 13px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.textAlign = 'center';
        ctx.fillStyle = liveColor;
        ctx.fillText(`LIVE: ${liveText}`, bx + boxW * 0.25, by + 20);
        ctx.fillStyle = calColor;
        ctx.fillText(`CAL: ${calText}`, bx + boxW * 0.75, by + 20);

        ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.fillStyle = '#cbd5e1';
        ctx.fillText(`OSD ROW2  L/C/R: ${row2} dB`, cx, by + 37);
      } else {
        const primaryText = state.mode === 'live' ? liveText : calText;
        const primaryCol = state.mode === 'live' ? liveColor : calColor;
        const boxW = 232;
        const bx = cx - boxW * 0.5, by = 8;
        ctx.fillStyle = theme.hudBg;
        ctx.strokeStyle = primaryCol;
        ctx.lineWidth = 1.2;
        roundRect(ctx, bx, by, boxW, 44, 8);
        ctx.fill();
        ctx.stroke();

        ctx.font = '700 14px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.textAlign = 'center';
        ctx.fillStyle = primaryCol;
        ctx.fillText(primaryText, cx, by + 21);

        ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.fillStyle = '#cbd5e1';
        ctx.fillText(`L/C/R  ${row2}`, cx, by + 37);
      }
      ctx.restore();
    }

    // Bottom-left IMU Status Pill
    ctx.save();
    const imuTxt = `IMU P ${tr.ip >= 0 ? '+' : ''}${tr.ip.toFixed(1)}° · R ${tr.ir >= 0 ? '+' : ''}${tr.ir.toFixed(1)}°`;
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    const iw = ctx.measureText(imuTxt).width + 12;
    ctx.fillStyle = theme.hudBg;
    roundRect(ctx, 8, h - 42, iw, 20, 5);
    ctx.fill();
    ctx.fillStyle = '#cbd5e1';
    ctx.textAlign = 'left';
    ctx.fillText(imuTxt, 14, h - 28.5);
    ctx.restore();
  }

  // =========================================================================
  // 6. SYNCHRONIZED MINI TOP-DOWN TACTICAL MAP (2D ENU)
  // =========================================================================
  function drawMap() {
    const { ctx, w, h } = prepCanvas(mapCanvas);
    const pk = currentPack();
    const frames = currentFrames();
    const idx = state.frameIdx;
    const f = frames[idx];
    const cal = state.calSeries[idx];
    const tr = getInterpTrue();
    const boreBrg = ((pk.bore_brg_tn || 0) + (f[24] || 0) + 360) % 360;
    const boreRad = boreBrg * Math.PI / 180;
    const roadBrg = pk.road_brg_tn;
    const rxE = f[25] || 0, rxN = f[26] || 0;

    ctx.fillStyle = theme.mapBg;
    ctx.fillRect(0, 0, w, h);

    let minE = -60, maxE = 60, minN = -60, maxN = 60;
    if (state.mapZoomRx) {
      const b0Rad = boreRad;
      const cE = rxE + Math.sin(b0Rad) * 60, cN = rxN + Math.cos(b0Rad) * 60;
      minE = cE - 155; maxE = cE + 155; minN = cN - 155; maxN = cN + 155;
    } else {
      minE = 0; maxE = 0; minN = 0; maxN = 0;
      for (let i = 0; i < frames.length; i++) {
        const e = frames[i][1], n = frames[i][2];
        const re = frames[i][25] || 0, rn = frames[i][26] || 0;
        if (e < minE) minE = e;
        if (e > maxE) maxE = e;
        if (n < minN) minN = n;
        if (n > maxN) maxN = n;
        if (re < minE) minE = re;
        if (re > maxE) maxE = re;
        if (rn < minN) minN = rn;
        if (rn > maxN) maxN = rn;
      }
      const pad = Math.max(maxE - minE, maxN - minN, 80) * 0.14;
      minE -= pad; maxE += pad; minN -= pad; maxN += pad;
    }

    const spanE = Math.max(maxE - minE, 40);
    const spanN = Math.max(maxN - minN, 40);
    const padPx = 16;
    const scale = Math.min((w - 2 * padPx) / spanE, (h - 2 * padPx) / spanN);
    const midE = 0.5 * (minE + maxE), midN = 0.5 * (minN + maxN);

    const toXY = (e, n) => ({
      x: w * 0.5 + (e - midE) * scale,
      y: h * 0.5 - (n - midN) * scale,
    });
    const pRx = toXY(rxE, rxN);

    const gridStep = spanE > 600 ? 250 : (spanE > 250 ? 100 : (spanE > 80 ? 50 : 20));
    ctx.strokeStyle = theme.gridLine;
    ctx.lineWidth = 1;
    for (let e = Math.ceil(minE / gridStep) * gridStep; e <= maxE; e += gridStep) {
      const p = toXY(e, 0);
      ctx.beginPath(); ctx.moveTo(p.x, 0); ctx.lineTo(p.x, h); ctx.stroke();
    }
    for (let n = Math.ceil(minN / gridStep) * gridStep; n <= maxN; n += gridStep) {
      const p = toXY(0, n);
      ctx.beginPath(); ctx.moveTo(0, p.y); ctx.lineTo(w, p.y); ctx.stroke();
    }

    const sectorLen = Math.max(spanE, spanN) * 1.4;
    const rayPt = (azDeg, distM) => {
      const bRad = (boreBrg - azDeg) * Math.PI / 180;
      return toXY(rxE + Math.sin(bRad) * distM, rxN + Math.cos(bRad) * distM);
    };
    const roadPt = (distM) => {
      const bRad = roadBrg * Math.PI / 180;
      return toXY(rxE + Math.sin(bRad) * distM, rxN + Math.cos(bRad) * distM);
    };

    function drawSector(halfDeg, fillStyle) {
      ctx.beginPath();
      ctx.moveTo(pRx.x, pRx.y);
      for (let a = -halfDeg; a <= halfDeg; a += 3) {
        const pt = rayPt(a, sectorLen);
        ctx.lineTo(pt.x, pt.y);
      }
      ctx.closePath();
      ctx.fillStyle = fillStyle;
      ctx.fill();
    }
    drawSector(45, theme.mapSector45);
    drawSector(30, theme.mapSector30);

    ctx.save();
    ctx.setLineDash([3, 4]);
    ctx.strokeStyle = theme.border;
    ctx.lineWidth = 1;
    for (const a of [-45, -30, 30, 45]) {
      const pt = rayPt(a, sectorLen);
      ctx.beginPath(); ctx.moveTo(pRx.x, pRx.y); ctx.lineTo(pt.x, pt.y); ctx.stroke();
    }
    if (roadBrg !== null && roadBrg !== undefined) {
      const pRoad = roadPt(sectorLen);
      ctx.setLineDash([6, 4]);
      ctx.strokeStyle = theme.roadDash;
      ctx.lineWidth = 1.4;
      ctx.beginPath(); ctx.moveTo(pRx.x, pRx.y); ctx.lineTo(pRoad.x, pRoad.y); ctx.stroke();
    }
    ctx.restore();

    // If RX is airborne (e.g. 13 Dec F3), draw RX carrier flight path too
    if (pk.airborne_rx) {
      ctx.beginPath();
      for (let i = 0; i < frames.length; i++) {
        const p = toXY(frames[i][25] || 0, frames[i][26] || 0);
        if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
      }
      ctx.strokeStyle = theme.fg;
      ctx.globalAlpha = 0.25;
      ctx.lineWidth = 1.3;
      ctx.stroke();
      ctx.beginPath();
      for (let i = 0; i <= idx; i++) {
        const p = toXY(frames[i][25] || 0, frames[i][26] || 0);
        if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
      }
      ctx.strokeStyle = theme.fg;
      ctx.globalAlpha = 0.75;
      ctx.lineWidth = 1.8;
      ctx.stroke();
      ctx.globalAlpha = 1;
    }

    // Full flight track (faint)
    ctx.beginPath();
    for (let i = 0; i < frames.length; i++) {
      const p = toXY(frames[i][1], frames[i][2]);
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    }
    ctx.strokeStyle = theme.muted;
    ctx.globalAlpha = 0.35;
    ctx.lineWidth = 1.4;
    ctx.stroke();
    ctx.globalAlpha = 1;

    // Completed track up to current time
    ctx.beginPath();
    for (let i = 0; i <= idx; i++) {
      const p = toXY(frames[i][1], frames[i][2]);
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    }
    ctx.strokeStyle = theme.trueCol;
    ctx.globalAlpha = 0.85;
    ctx.lineWidth = 2.0;
    ctx.stroke();
    ctx.globalAlpha = 1;

    // Live Estimated Bearing Rays from Pi
    const rayDist = Math.max(tr.d * 1.15, 160);
    if ((state.mode === 'live' || state.mode === 'both') && f[15] !== null) {
      const pe = rayPt(f[15], rayDist);
      ctx.save();
      ctx.strokeStyle = theme.liveCol;
      ctx.lineWidth = 2.0;
      ctx.setLineDash([5, 4]);
      ctx.beginPath(); ctx.moveTo(pRx.x, pRx.y); ctx.lineTo(pe.x, pe.y); ctx.stroke();
      ctx.restore();
    }
    if ((state.mode === 'cal' || state.mode === 'both') && cal.az !== null) {
      const pe = rayPt(cal.az, rayDist);
      ctx.save();
      ctx.strokeStyle = theme.calCol;
      ctx.lineWidth = 2.2;
      ctx.beginPath(); ctx.moveTo(pRx.x, pRx.y); ctx.lineTo(pe.x, pe.y); ctx.stroke();
      ctx.restore();
    }

    // Pi RX Origin Triangle
    ctx.save();
    ctx.translate(pRx.x, pRx.y);
    ctx.rotate(boreRad);
    ctx.fillStyle = theme.fg;
    ctx.beginPath();
    ctx.moveTo(0, -7); ctx.lineTo(5, 6); ctx.lineTo(-5, 6);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
    ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillStyle = theme.fg;
    ctx.textAlign = 'left';
    ctx.fillText('RX', pRx.x + 8, pRx.y - 4);

    // Animated True Drone Dot
    const pD = toXY(tr.e, tr.n);
    ctx.beginPath();
    ctx.arc(pD.x, pD.y, 9, 0, Math.PI * 2);
    ctx.fillStyle = theme.trueGlow;
    ctx.fill();
    ctx.beginPath();
    ctx.arc(pD.x, pD.y, 4.5, 0, Math.PI * 2);
    ctx.fillStyle = theme.trueCol;
    ctx.fill();
    ctx.strokeStyle = theme.mapBg;
    ctx.lineWidth = 1.4;
    ctx.stroke();

    // North Arrow & Scale Bar
    ctx.save();
    ctx.fillStyle = theme.muted;
    ctx.strokeStyle = theme.muted;
    ctx.font = '700 11px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'center';
    ctx.fillText('N', w - 18, 16);
    ctx.beginPath();
    ctx.moveTo(w - 18, 20); ctx.lineTo(w - 18, 34);
    ctx.moveTo(w - 22, 24); ctx.lineTo(w - 18, 20); ctx.lineTo(w - 14, 24);
    ctx.lineWidth = 1.4;
    ctx.stroke();

    const barM = spanE > 600 ? 250 : (spanE > 220 ? 100 : 50);
    const barPx = barM * scale;
    ctx.beginPath();
    ctx.moveTo(10, h - 12); ctx.lineTo(10 + barPx, h - 12);
    ctx.moveTo(10, h - 16); ctx.lineTo(10, h - 8);
    ctx.moveTo(10 + barPx, h - 16); ctx.lineTo(10 + barPx, h - 8);
    ctx.stroke();
    ctx.textAlign = 'left';
    ctx.fillText(`${barM} m`, 10, h - 19);
    ctx.restore();
  }

  // =========================================================================
  // 7. COLOR-CODED TIMELINE SCRUBBER
  // =========================================================================
  function statusColor(st, bnr) {
    if (st === 0 || st === 4) return theme.trueCol;
    const b = st === 5 ? bnr : st;
    if (b === 2) return theme.upCol;
    if (b === 1) return theme.liveCol;
    return theme.weakCol;
  }

  function drawTimeline() {
    const { ctx, w, h } = prepCanvas(tlCanvas);
    const frames = currentFrames();
    const n = frames.length;
    const tMax = Math.max(frames[n - 1][0], 0.1);

    ctx.clearRect(0, 0, w, h);

    const drawBand = (y, bh, getColFn, label) => {
      const stepPx = Math.max(1, w / n);
      for (let i = 0; i < n; i++) {
        const x = (frames[i][0] / tMax) * w;
        ctx.fillStyle = getColFn(i);
        ctx.fillRect(x, y, stepPx + 0.8, bh);
      }
      ctx.font = '700 10px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillStyle = theme.hudBg;
      const lw = ctx.measureText(label).width + 8;
      roundRect(ctx, 5, y + 2, lw, 14, 3);
      ctx.fill();
      ctx.fillStyle = '#f8fafc';
      ctx.textAlign = 'left';
      ctx.fillText(label, 9, y + 12);
    };

    if (state.mode === 'both') {
      drawBand(5, 20, i => statusColor(frames[i][19], frames[i][20]), 'LIVE');
      drawBand(30, 20, i => statusColor(state.calSeries[i].st, state.calSeries[i].bnr), 'CAL');
    } else if (state.mode === 'live') {
      drawBand(7, h - 14, i => statusColor(frames[i][19], frames[i][20]), 'LIVE MODEL');
    } else {
      drawBand(7, h - 14, i => statusColor(state.calSeries[i].st, state.calSeries[i].bnr), 'OUTDOOR CAL');
    }

    ctx.fillStyle = theme.fg;
    for (const ev of (currentPack().events || [])) {
      const x = (ev.t / tMax) * w;
      ctx.beginPath();
      ctx.moveTo(x, 0); ctx.lineTo(x + 3.5, 4); ctx.lineTo(x, 8); ctx.lineTo(x - 3.5, 4);
      ctx.closePath();
      ctx.fill();
    }

    const px = clamp((state.playTime / tMax) * w, 1, w - 1);
    ctx.strokeStyle = theme.fg;
    ctx.lineWidth = 2.2;
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, h); ctx.stroke();
  }

  // =========================================================================
  // 8. ROLLING ERROR SPARKLINE (30 s window, +-25 deg)
  // =========================================================================
  function drawSparkline() {
    const { ctx, w, h } = prepCanvas(sparkCanvas);
    const frames = currentFrames();
    const tCur = frames[state.frameIdx][0];
    const winS = 30.0;
    const tStart = Math.max(0, tCur - winS * 0.8);
    const tEnd = tStart + winS;

    ctx.clearRect(0, 0, w, h);

    const maxDeg = 25.0;
    const yOf = (deg) => h * 0.5 - (clamp(deg, -maxDeg, maxDeg) / maxDeg) * (h * 0.44);
    const xOf = (t) => ((t - tStart) / winS) * w;

    ctx.fillStyle = theme.trueGlow;
    ctx.fillRect(0, yOf(5), w, yOf(-5) - yOf(5));

    ctx.strokeStyle = theme.gridLine;
    ctx.lineWidth = 1;
    for (const g of [-15, 0, 15]) {
      const y = yOf(g);
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
    }

    const plotSeries = (getVal, col, dashed) => {
      ctx.save();
      ctx.strokeStyle = col;
      ctx.lineWidth = dashed ? 1.3 : 1.9;
      if (dashed) ctx.setLineDash([4, 3]);
      ctx.beginPath();
      let pen = false;
      for (let i = 0; i < frames.length; i++) {
        const t = frames[i][0];
        if (t < tStart) continue;
        if (t > tEnd) break;
        const v = getVal(i);
        if (v === null) { pen = false; continue; }
        const x = xOf(t), y = yOf(v);
        if (!pen) { ctx.moveTo(x, y); pen = true; }
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    };

    if (state.mode === 'live' || state.mode === 'both') {
      plotSeries(i => frames[i][15] !== null ? frames[i][15] - frames[i][6] : null, theme.liveCol, false);
      plotSeries(i => frames[i][16] !== null ? frames[i][16] - frames[i][7] : null, theme.liveCol, true);
    }
    if (state.mode === 'cal' || state.mode === 'both') {
      plotSeries(i => state.calSeries[i].az !== null ? state.calSeries[i].az - frames[i][6] : null, theme.calCol, false);
      plotSeries(i => (state.calSeries[i].el !== null && state.calSeries[i].elPolled) ? state.calSeries[i].el - frames[i][7] : null, theme.calCol, true);
    }

    const xc = xOf(tCur);
    ctx.strokeStyle = theme.fg;
    ctx.globalAlpha = 0.65;
    ctx.lineWidth = 1.3;
    ctx.beginPath(); ctx.moveTo(xc, 0); ctx.lineTo(xc, h); ctx.stroke();
    ctx.globalAlpha = 1;

    ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillStyle = theme.muted;
    ctx.textAlign = 'left';
    ctx.fillText('+25°', 4, 11);
    ctx.fillText(' 0°', 4, yOf(0) - 2);
    ctx.fillText('-25°', 4, h - 4);
    ctx.textAlign = 'right';
    ctx.fillText('±5° band', w - 4, yOf(5) - 2);
  }

  // =========================================================================
  // 9. DOM TELEMETRY & SNR BAR UPDATER
  // =========================================================================
  function updateTelemetryUI() {
    const frames = currentFrames();
    const idx = state.frameIdx;
    const f = frames[idx];
    const cal = state.calSeries[idx];
    const tr = getInterpTrue();
    const dur = currentPack().dur_s;

    document.getElementById('time-readout').textContent = `${fmtClock(tr.t)} / ${fmtClock(dur)}`;
    document.getElementById('frame-readout').textContent = `Frame ${idx + 1} / ${frames.length}`;

    const setBar = (idBar, idVal, snr) => {
      const bEl = document.getElementById(idBar);
      const vEl = document.getElementById(idVal);
      if (snr === null || snr === undefined) {
        bEl.style.width = '0%';
        vEl.textContent = '—';
      } else {
        bEl.style.width = `${clamp((snr / 45) * 100, 0, 100).toFixed(1)}%`;
        vEl.textContent = `${snr.toFixed(1)} dB`;
      }
    };
    setBar('bar-l', 'val-l', f[8]);
    setBar('bar-c', 'val-c', f[9]);
    setBar('bar-r', 'val-r', f[10]);
    setBar('bar-u', 'val-u', f[11]);

    const capMs = f[23];
    const hz = capMs > 0 ? (1000 / capMs) : 25.6;
    document.getElementById('rf-rate-badge').textContent = `${hz.toFixed(1)} Hz · ${capMs.toFixed(1)} ms`;

    const dAzLive = f[15] !== null ? f[15] - tr.az : null;
    const dElLive = f[16] !== null ? f[16] - tr.el : null;
    const dAzCal = cal.az !== null ? cal.az - tr.az : null;
    const dElCal = (cal.el !== null && cal.elPolled) ? cal.el - tr.el : null;

    const kpiDaz = document.getElementById('kpi-daz');
    const kpiDel = document.getElementById('kpi-del');
    const kpiRes = document.getElementById('kpi-res');

    if (state.mode === 'both') {
      kpiDaz.textContent = `L ${fmtSigned(dAzLive)} · C ${fmtSigned(dAzCal)}`;
      kpiDel.textContent = `L ${fmtSigned(dElLive)} · C ${fmtSigned(dElCal)}`;
      kpiRes.textContent = `L ${f[17].toFixed(2)} · C ${cal.res.toFixed(2)} dB`;
    } else if (state.mode === 'live') {
      kpiDaz.textContent = fmtSigned(dAzLive);
      kpiDel.textContent = fmtSigned(dElLive);
      kpiRes.textContent = `${f[17].toFixed(2)} dB`;
    } else {
      kpiDaz.textContent = fmtSigned(dAzCal);
      kpiDel.textContent = cal.elPolled ? fmtSigned(dElCal) : (cal.el !== null ? 'held (U unpolled)' : '—');
      kpiRes.textContent = `${cal.res.toFixed(2)} dB`;
    }

    const gainEl = document.getElementById('kpi-gain');
    gainEl.textContent = `${f[18]} dB${f[18] < 56 ? ' (AGC)' : ''}`;
    gainEl.style.color = f[18] < 56 ? theme.liveCol : theme.fg;

    document.getElementById('kpi-true').textContent =
      `${fmtSigned(tr.az)} / ${fmtSigned(tr.el)}`;
    document.getElementById('kpi-kin').textContent =
      `${Math.round(tr.d)}m · ${tr.h.toFixed(0)}m · ${tr.v.toFixed(1)}m/s`;
  }

  function drawAll() {
    drawFpv();
    drawMap();
    drawTimeline();
    drawSparkline();
    updateTelemetryUI();
  }

  // =========================================================================
  // 10. PLAYBACK LOOP & INTERACTION HANDLERS
  // =========================================================================
  function seekToTime(t) {
    const frames = currentFrames();
    const tMax = frames[frames.length - 1][0];
    state.playTime = clamp(t, frames[0][0], tMax);
    state.frameIdx = findFrameIndexForTime(frames, state.playTime);
    drawAll();
  }

  function stepFrames(delta) {
    state.playing = false;
    const frames = currentFrames();
    state.frameIdx = clamp(state.frameIdx + delta, 0, frames.length - 1);
    state.playTime = frames[state.frameIdx][0];
    updateControlsUI();
    drawAll();
  }

  function switchPack(key) {
    state.packKey = key;
    state.playing = false;
    recomputePack();
    buildEventButtons();
    const heroT = (FLIGHTS[key] && FLIGHTS[key].hero_t !== undefined) ? FLIGHTS[key].hero_t : 0.0;
    seekToTime(heroT);
    updateControlsUI();
  }

  function setMode(m) {
    state.mode = m;
    updateControlsUI();
    drawAll();
  }

  let lastRaf = null;
  function rafLoop(ts) {
    if (lastRaf === null) lastRaf = ts;
    const dt = Math.min((ts - lastRaf) / 1000, 0.1);
    lastRaf = ts;
    if (state.playing) {
      const frames = currentFrames();
      const tMax = frames[frames.length - 1][0];
      state.playTime += dt * state.speed;
      if (state.playTime >= tMax) {
        state.playTime = tMax;
        state.playing = false;
        updateControlsUI();
      }
      state.frameIdx = findFrameIndexForTime(frames, state.playTime);
      drawAll();
    }
    requestAnimationFrame(rafLoop);
  }

  btnModeLive.addEventListener('click', () => setMode('live'));
  btnModeCal.addEventListener('click', () => setMode('cal'));
  btnModeBoth.addEventListener('click', () => setMode('both'));

  togAnts.addEventListener('click', () => { state.showAnts = !state.showAnts; updateControlsUI(); drawFpv(); });
  togTrail.addEventListener('click', () => { state.showTrail = !state.showTrail; updateControlsUI(); drawFpv(); });
  togOsd.addEventListener('click', () => { state.showOsd = !state.showOsd; updateControlsUI(); drawFpv(); });
  btnMapZoom.addEventListener('click', () => { state.mapZoomRx = !state.mapZoomRx; updateControlsUI(); drawMap(); });

  btnRestart.addEventListener('click', () => { seekToTime(0); });
  btnPrev.addEventListener('click', () => stepFrames(-1));
  btnNext.addEventListener('click', () => stepFrames(+1));
  btnPlay.addEventListener('click', () => {
    const frames = currentFrames();
    if (!state.playing && state.frameIdx >= frames.length - 1) {
      state.playTime = frames[0][0];
      state.frameIdx = 0;
    }
    state.playing = !state.playing;
    updateControlsUI();
  });

  document.querySelectorAll('.speed-btn').forEach(b => {
    b.addEventListener('click', () => {
      state.speed = parseFloat(b.dataset.speed);
      updateControlsUI();
    });
  });

  cSlider.addEventListener('input', () => {
    state.cOffsetDb = parseFloat(cSlider.value);
    recomputePack();
    updateControlsUI();
    drawAll();
  });
  btnCoff0.addEventListener('click', () => {
    state.cOffsetDb = 0.0;
    recomputePack();
    updateControlsUI();
    drawAll();
  });
  btnCoffDef.addEventListener('click', () => {
    state.cOffsetDb = OUTDOOR_CAL_AZ ? 3.5 : DEFAULT_C_OFFSET_DB;
    recomputePack();
    updateControlsUI();
    drawAll();
  });

  let scrubbing = false;
  function scrubFromClientX(clientX) {
    const rect = tlCanvas.getBoundingClientRect();
    const frac = clamp((clientX - rect.left) / Math.max(rect.width, 1), 0, 1);
    const frames = currentFrames();
    const tMax = frames[frames.length - 1][0];
    seekToTime(frac * tMax);
  }
  tlCanvas.addEventListener('pointerdown', (e) => {
    scrubbing = true;
    tlCanvas.setPointerCapture(e.pointerId);
    scrubFromClientX(e.clientX);
  });
  tlCanvas.addEventListener('pointermove', (e) => {
    const rect = tlCanvas.getBoundingClientRect();
    const frac = clamp((e.clientX - rect.left) / Math.max(rect.width, 1), 0, 1);
    const frames = currentFrames();
    const tMax = frames[frames.length - 1][0];
    const hi = findFrameIndexForTime(frames, frac * tMax);
    const hf = frames[hi], hc = state.calSeries[hi];
    const nm = (st, bnr) => (st === 0 || st === 4) ? 'LOCK' : ((st === 5 ? bnr : st) === 2 ? 'UP' : ((st === 5 ? bnr : st) === 1 ? 'SIDE' : 'WEAK'));
    tlTip.textContent = `${hf[0].toFixed(1)}s · ${Math.round(hf[3])}m · L:${nm(hf[19], hf[20])} / C:${nm(hc.st, hc.bnr)}`;
    tlTip.classList.remove('hidden');
    const tipX = clamp(e.clientX - rect.left - tlTip.offsetWidth * 0.5, 4, rect.width - tlTip.offsetWidth - 4);
    tlTip.style.left = `${tipX}px`;
    if (scrubbing) scrubFromClientX(e.clientX);
  });
  tlCanvas.addEventListener('pointerup', () => { scrubbing = false; });
  tlCanvas.addEventListener('pointerleave', () => { scrubbing = false; tlTip.classList.add('hidden'); });

  window.addEventListener('keydown', (e) => {
    const tag = (e.target && e.target.tagName) || '';
    if (tag === 'INPUT' || tag === 'TEXTAREA') return;
    if (e.code === 'Space') {
      e.preventDefault();
      btnPlay.click();
    } else if (e.code === 'ArrowLeft') {
      e.preventDefault();
      stepFrames(e.shiftKey ? -10 : -1);
    } else if (e.code === 'ArrowRight') {
      e.preventDefault();
      stepFrames(e.shiftKey ? +10 : +1);
    } else if (e.key === '1') {
      setMode('live');
    } else if (e.key === '2') {
      setMode('cal');
    } else if (e.key === '3') {
      setMode('both');
    } else if (e.key === 'r' || e.key === 'R' || e.code === 'Home') {
      seekToTime(0);
    }
  });

  const onThemeChange = () => { readTheme(); drawAll(); };
  window.addEventListener('themechange', onThemeChange);
  new MutationObserver(onThemeChange).observe(document.documentElement, {
    attributes: true, attributeFilter: ['class', 'style']
  });
  const ro = new ResizeObserver(() => drawAll());
  [fpvCanvas, mapCanvas, tlCanvas, sparkCanvas].forEach(c => ro.observe(c));

  readTheme();
  recomputePack();
  buildEventButtons();
  seekToTime(currentPack().hero_t || 0.0);
  updateControlsUI();
  requestAnimationFrame(rafLoop);
}
</script>
</body>
</html>
'''

if __name__ == '__main__':
    main()
