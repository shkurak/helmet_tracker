"""Decode analog FPV video (FM, PAL composite) from a HackRF .cs8 capture, in colour or greyscale.

FM demod -> 6 MHz low-pass -> hsync (low-frequency pulses ~4.7 us) and vsync (broad pulses ~27 us) -> fields of 312 lines.
Colour (PAL): chroma = band-pass around 4.43 MHz, luma = rest. Chroma is mixed to baseband with a free-running
subcarrier on the absolute sample clock; each line's burst gives the reference phase (burst sits at 180 deg +-45 deg,
the sign alternating per line = PAL V switch) and amplitude (automatic colour gain). U/V are averaged over two lines
(PAL delay line) to cancel hue errors.

    python3 src/fpv_video_decode.py captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8 --start 1 --fields 4 --out frames.png
"""
import argparse
import numpy as np
from scipy import signal
from PIL import Image

FS = 20e6
FSC = 4.43361875e6     # PAL colour subcarrier
LINE = 1280            # 64 us at 20 Msps (PAL)
FIELD_LINES = 312
ACTIVE0, ACTIVE1 = int(12e-6 * FS), int(64e-6 * FS)   # active video within a line
BURST0, BURST1 = int(6.2e-6 * FS), int(7.4e-6 * FS)   # middle of the colour burst (5.6..7.85 us after sync edge)
BURST_REL = 0.15 / 0.7  # burst amplitude relative to the black-white span (+-150 mV vs 700 mV)
WIDTH = 720


def demod(path, start_s, dur_s):
    n = int(dur_s * FS)
    x = np.fromfile(path, dtype=np.int8, count=2 * n, offset=2 * int(start_s * FS)).astype(np.float32)
    return demod_iq(x[0::2] + 1j * x[1::2])


def demod_iq(iq, chan=6e6):
    """FM demod of complex samples at FS -> instantaneous frequency in rad/sample, 6 MHz low-passed.
    chan: channel filter (+-Hz) before the demod, so a strong neighbour channel at the capture edge does not
    capture the FM demod (2026-11-12: drone 20 MHz away at 0.5 m broke sync without it; clean signal unaffected)."""
    if chan:
        iq = signal.filtfilt(signal.firwin(127, chan, fs=FS), 1, iq)
    f = np.angle(iq[1:] * np.conj(iq[:-1]))
    b = signal.firwin(63, 6e6, fs=FS)
    return signal.filtfilt(b, 1, f).astype(np.float32)


def low_runs(v, thr):
    """(start, length) of runs where v < thr."""
    m = np.concatenate(([0], (v < thr).astype(np.int8), [0]))
    d = np.diff(m)
    s, e = np.flatnonzero(d == 1), np.flatnonzero(d == -1)
    return s, e - s


def find_lines(v):
    """Per field: array of FIELD_LINES line start positions (hsync leading edge). Also black/white levels."""
    sm = np.convolve(v, np.ones(10) / 10, mode="same")
    tip, mid = np.percentile(sm, 1), np.percentile(sm, 50)
    s, ln = low_runs(sm, tip + 0.4 * (mid - tip))
    hs = s[(ln > 60) & (ln < 130)]            # hsync starts
    broad = s[(ln > 350) & (ln < 650)]          # vsync broad pulses (~27 us)
    vs = broad[np.concatenate(([True], np.diff(broad) > 20 * LINE))]
    post = np.array([np.median(sm[h + 120:h + 180]) for h in hs[:2000] if h + 180 < len(sm)])
    black, white = np.median(post), np.percentile(sm, 99.5)
    print(f"hsync {len(hs)}, vsync groups {len(vs)}, sync tip {tip:.3f} black {black:.3f} white {white:.3f} rad/sample")

    fields = []
    for v0 in vs:
        # alternate PAL fields start on a half line: align the grid to the first real hsync after vsync
        j = np.searchsorted(hs, v0 + 9 * LINE)
        if j >= len(hs):
            continue
        pos, starts = hs[j] - 9 * LINE, []
        for _ in range(FIELD_LINES):
            j = np.searchsorted(hs, pos - 15)
            if j < len(hs) and abs(hs[j] - pos) <= 15:
                pos = hs[j]                       # snap to the real hsync edge
            if pos + LINE > len(v):
                break
            starts.append(pos)
            pos += LINE
        if len(starts) == FIELD_LINES:
            fields.append(np.array(starts))
    return fields, black, white


def line_px(x, p):
    return signal.resample(x[p + ACTIVE0:p + ACTIVE1], WIDTH, axis=0)


def render_mono(v, starts, black, white):
    img = (np.array([line_px(v, p) for p in starts]) - black) / (white - black)
    return np.clip(img * 255, 0, 255).astype(np.uint8)


def render_colour(v, starts, black, white, sat=1.0):
    span = white - black
    n = np.arange(len(v))
    bp = signal.firwin(101, [3.3e6, 5.5e6], pass_zero=False, fs=FS)
    c = signal.filtfilt(bp, 1, v)
    y = v - c
    lp = signal.firwin(101, 1.3e6, fs=FS)
    # w = U + jV (up to a common phase): chroma = U sin wt + V cos wt -> 2*LP(c e^-jwt) = V - jU, times j
    w = 1j * 2 * signal.filtfilt(lp, 1, c * np.exp(-2j * np.pi * FSC / FS * n))

    burst = np.array([w[p + BURST0:p + BURST1].mean() for p in starts])
    amp = np.abs(burst)
    good = amp > 0.3 * np.median(amp)
    ph = np.angle(burst)
    # PAL switch: burst phase steps +-90 deg line to line; k = +1 on lines with burst at 225 deg (V inverted)
    d = np.angle(np.exp(1j * np.diff(ph)))
    alt = (-1.0) ** np.arange(1, len(ph))
    ok = good[1:] & good[:-1]
    parity = np.sign(np.sum(alt[ok] * np.sign(d[ok]))) or 1.0
    k = parity * (-1.0) ** np.arange(len(ph))
    centre = ph - np.deg2rad(45) * k            # burst phase without the V-switch swing = -U axis
    # smooth the reference over 3 lines (burst noise); unwrap first
    cu = np.unwrap(np.where(good, centre, np.nan)[good])
    centre_s = np.full(len(ph), np.nan)
    centre_s[good] = np.convolve(np.pad(cu, 1, mode="edge"), np.ones(3) / 3, mode="valid")
    gain = BURST_REL * span / np.median(amp[good])

    Y, U, V = [], [], []
    for i, p in enumerate(starts):
        Y.append((line_px(y, p) - black) / span)
        if not good[i]:
            U.append(np.zeros(WIDTH)); V.append(np.zeros(WIDTH)); continue
        z = line_px(w, p) * np.exp(-1j * (centre_s[i] - np.pi)) * gain / span
        U.append(z.real); V.append(-k[i] * z.imag)     # V inverted on k=+1 lines
    Y, U, V = np.array(Y), np.array(U), np.array(V)
    # PAL delay line: average chroma with the previous line
    U[1:] = 0.5 * (U[1:] + U[:-1]); V[1:] = 0.5 * (V[1:] + V[:-1])
    U *= sat; V *= sat
    R = Y + V / 0.877
    B = Y + U / 0.493
    G = (Y - 0.299 * R - 0.114 * B) / 0.587
    rgb = np.stack([R, G, B], axis=-1)
    return np.clip(rgb * 255, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--start", type=float, default=0.0, help="seconds into the file")
    ap.add_argument("--fields", type=int, default=4)
    ap.add_argument("--mono", action="store_true", help="greyscale only")
    ap.add_argument("--sat", type=float, default=1.0, help="colour saturation multiplier")
    ap.add_argument("--out", default="fpv_frames.png")
    a = ap.parse_args()
    v = demod(a.file, a.start, (a.fields + 2) / 50)
    fields, black, white = find_lines(v)
    fields = fields[: a.fields]
    if not fields:
        raise SystemExit("no complete field found")
    if a.mono:
        imgs = [Image.fromarray(render_mono(v, f, black, white)) for f in fields]
    else:
        imgs = [Image.fromarray(render_colour(v, f, black, white, a.sat)) for f in fields]
    # each field 312 lines -> stretch x2 vertically for a 4:3-ish look
    tiles = [im.resize((WIDTH, 2 * FIELD_LINES), Image.NEAREST) for im in imgs]
    sheet = Image.new(tiles[0].mode, (WIDTH * min(2, len(tiles)), 2 * FIELD_LINES * ((len(tiles) + 1) // 2)))
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % 2) * WIDTH, (i // 2) * 2 * FIELD_LINES))
    sheet.save(a.out)
    print(f"{len(fields)} fields -> {a.out}")


if __name__ == "__main__":
    main()
