# Helmet tracker test, 15 Nov 2026: conclusions

Bench and yard, real FPV drone (A8 5725 MHz, 25 mW, analog video), Pluto on the Pi, `head_app.py --band`,
calibration `cal/head_curve_20261115_1332.json` (27058fe), code 95f1cba.

## User's verdict

**Too slow, and it often loses the drone.** Standing still with the drone in front, the lock is good (±1–3°, pointer on
the drone, also when nodding). With the drone moving, or a fast head turn, it falls behind and drops into search.
This is the main problem to fix.

## What works

- Lock on a still drone: bearing steady within ±3°, SNR 30–35 dB at a few metres.
- Per-tilt curves: the −10° bearing error at tilt +20 is gone.
- OSD pointer height follows nodding (fix 4).
- C3 reboot recovers on its own (fix 1, tested with an OTA reboot): C3 RESET → gyro check → search.
- SIGTERM stops cleanly, head off (fix 2).
- Pan logged at capture time (fixes 5/6/10). In search the pan at log time was ~3° later at 30°/s.

## Why it is slow / loses the drone (from the logs)

1. **Lost although the signal was strong** (3 losses analysed, log `head_run_20261115_1438`). Each one happened
   right after a re-centre during a head turn. Heading hold keeps the pan moving while the wearer turns, so
   `settle()` never saw the pan stop and waited its full 2 s. By then the last good reading was older than
   `--lost` 2 s, and the lock gave up with SNR 33–35. **Fixed in 95f1cba** (the wait for our own move no longer
   counts as lost). Not yet tested on a flying drone.
2. **Blind time after every move.** A re-centre waits for up to 2 s for the pan to stop (`settle`), then ignores
   readings for up to 0.7 s (`--settle-max`). Before moving, it needs 3 angles beyond the 8° deadband (one reading
   if more than 16° off). At ~3 updates/s that is about 1 s to decide, plus 1–3 s blind after the move. A drone that
   crosses the ±28° curve in a second is gone before the head has caught up.
3. **Slow update rate: ~3 per second.** Lock records are ~0.3 s apart. Each capture starts a new `iio_readdev`
   process. The process start-up plus the USB transfer looks like most of the time; the maths takes ~0.1 s (from
   the 3° pan difference at 30°/s). *Not measured separately yet.*
4. **Narrow curve: ±28°.** Beyond it, only the side is known and the lock steps 30° blind (`--side-step`). One step
   per update, with a settle each time.
5. **Search after a loss takes ~25–30 s.** It sweeps a full 360° at 30°/s for each of two tilts and always starts
   from scratch, even when the drone was just lost a few degrees past the edge. This is most of the "very slow" the
   user saw.
6. **Strong reflections nearby:** the second-best direction in search was 25–28 dB against 32–35 for the drone.
   That's enough margin to find the drone, but a moving drone near a wall may pull the lock onto a reflection.
7. **Tilt hill-climb walks off on noise:** once it climbed to +50 with the drone ~90° to the side at head height;
   each probe lost only 0–2 dB (review finding 12).

## Fixed mode (tried at the end)

`head_app.py fixed`: the head is held at the helmet front (tilt 0), with no motion at all, and the bearing comes
from the curve only. It removes all the motion delays in 2–4. It sees only ±28° (beyond that, the side only), and
it updates at the same ~3/s. **Not yet tested with the drone transmitting** (the drone was off by then).

## Other issues found

- **OSD:** stuck on old text after the user's technical service. The module answers no MSP requests; the Pi side is
  fine (no console on the port, UART on, nothing else holds it), so it's the wiring or power.
- **Home Wi-Fi** disappeared during the test; the C3 OTA fell back to the phone hotspot. `helmet.local` does not
  resolve on the hotspot (the Pi was at 10.197.10.159).
- **The Pi lost power twice** (switched off by the user); nothing starts head_app on boot.

## What to fix, in order (simplest first, each with a check)

1. **Measure the update time budget** on the Pi: capture vs maths. The aim is to know how much 10 updates/s needs.
2. **Faster capture:** keep one libiio stream open (python `iio` / `adi`) instead of a new `iio_readdev` per
   reading, and a smaller capture if SNR allows. Target ≥10 updates/s.
3. **Lock without blind waits:** use the bearing (now known at capture time, pan included) on every update.
   Command the head straight to the bearing, with no "wait until the pan stops" and no settle window; the pan at
   capture makes each reading valid while moving.
4. **After a loss, search locally first:** sweep ±60° around the last bearing at full servo speed, then the full turn.
5. **Wider curve:** calibrate ±60° or more, so the lock sees further out before it has to step blind.
6. Fixed mode with the drone flying, as a baseline for how fast the DF alone can follow.

Open review findings: 7 (settle after side-step), 8 (rehold gyro check), 9 (H windup at ±180), 11 (empty curves
crash), 12 (climb walks on noise), 13 (`--src-az` help sign), 14 (search travel); 3 (elevation vs curve) needs a
field test.
