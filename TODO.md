# TODO

## On the Raspberry Pi (needs Pi + Pluto + HackRF tone)

- [ ] **Fast capture test** (written 23 Nov, not run). Switch update is 0.67 s now, of which 2 x 12 ms is samples.
  1. Bindings: `python3 -c "import iio; print(iio.version)"`; if missing `sudo apt install python3-libiio`
     (libiio 0.2x API; v1.0 bindings differ and `df_live.FastCapture` would need porting).
  2. Copy `experiments/fast_cap_test.py`, `df_live.py`, `head_app.py` to the Pi (keep the 22 Nov `.bak` files).
  3. HackRF tone on (`tone.py 45 600`, 5820 MHz), Pluto at fc 5819.5, then `python3 fast_cap_test.py 2` and `... 1`:
     - ms per capture: iio_readdev vs open buffer (expect ~0.2 s vs ~12-15 ms) and with the tone maths.
     - freshness: after each CTRL flip, how many refills still show the old antenna's level. Must be <= kbufs
       (that many are thrown away in `FastCapture.read`); if more, raise the drop count.
  4. Bench check: `head_app.py fixed --cal cal/head_curve_20261122_1424_switch.json --switch-rx1 17 --fc 5819.5
     --tone 0.5 --gain 56 --fast-cap` (and `--mavic` with the drone). Compare update time and angles with the
     22 Nov bench log (`logs/head_fixed_20261122_1411.jsonl`, 0.67 s/update).
  5. If the maths (measure_cp on the Pi Zero) is now the slow part, time it separately before changing anything.
- [ ] Recalibrate the switch curve away from the metal whiteboard, or outdoors (~10 m).
