"""Usage: tail -n +1 -F logs/mavic_watch_long.log | python3 -u legacy/early_rf_2026-10/link_tracker.py

Read mavic_watch.py output on stdin; print a line only when the video link moves or disappears
(confirmed over 3 passes, ~12 s), plus errors. A pass keeps the current state if any wide region
still overlaps the tracked band by >= 5 MHz (10/20 MHz width switching), so Wi-Fi bursts elsewhere don't cause flips."""
import re
import sys

pat = re.compile(r"^(\S+) DETECT (\S+)-(\S+) MHz\s+centre (\S+)\s+width (\S+) MHz\s+\+(\S+) dB")
CONFIRM = 3
state = None  # centre MHz of the tracked link, or None
band = None   # (lo, hi) of the tracked link
cand, cand_n, lost_n = None, 0, 0


def wide(regs):
    return [r for r in regs if r[3] >= 8 and r[4] >= 3]


def close(t, regs):
    global state, band, cand, cand_n, lost_n
    w = wide(regs)
    detail = "; ".join(f"{r[0]:.1f}-{r[1]:.1f} ({r[3]:.0f} MHz) +{r[4]:.1f}dB" for r in regs) or "nothing"
    if state is not None and any(min(r[1], band[1]) - max(r[0], band[0]) >= 5 for r in w):
        cand, cand_n, lost_n = None, 0, 0
        return
    if state is not None:
        lost_n += 1
        if lost_n == CONFIRM:
            print(f"{t} LOST link at {state:.1f} MHz   [now: {detail}]", flush=True)
    # candidate new channel: widest wide region, must persist CONFIRM passes
    if w:
        r = max(w, key=lambda r: r[3])
        if cand is not None and abs(r[2] - cand) <= 3:
            cand_n += 1
        else:
            cand, cand_n = r[2], 1
        if cand_n >= CONFIRM:
            print(f"{t} LINK at {r[0]:.1f}-{r[1]:.1f} MHz centre {r[2]:.1f} width {r[3]:.0f} MHz +{r[4]:.1f}dB"
                  f" (was {'none' if state is None else f'{state:.1f}'})   [all: {detail}]", flush=True)
            state, band, cand, cand_n, lost_n = r[2], (r[0], r[1]), None, 0, 0
    else:
        cand, cand_n = None, 0
    if state is not None and lost_n >= CONFIRM and not w:
        state = None


cur_t, regs = None, []
for line in sys.stdin:
    if re.search(r"Traceback|Error|rror:", line):
        print("WATCHER ERROR: " + line.strip(), flush=True)
        continue
    t = line.split(" ", 1)[0]
    if t != cur_t and cur_t is not None:
        close(cur_t, regs)
        regs = []
    cur_t = t
    m = pat.match(line)
    if m:
        regs.append(tuple(float(x) for x in m.groups()[1:]))
