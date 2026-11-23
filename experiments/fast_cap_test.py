"""Timing test: iio_readdev per capture (now) vs one persistent libiio buffer. Run on the Pi, HackRF tone on.
python3 fast_cap_test.py [kbufs]
Part 3 checks freshness: after a switch flip, which refill first shows the new antenna's level."""
import subprocess, sys, time
import numpy as np
import iio
import gpiod
from gpiod.line import Direction, Value

URI, N, PIN, FS, TONE = 'usb:1.2.5', 240000, 17, 20e6, 0.5e6
KB = int(sys.argv[1]) if len(sys.argv) > 1 else 2


def tone_db(x):
    x = x - x.mean()
    f = np.fft.fftshift(np.fft.fft(x[:65536] * np.hanning(65536)))
    k = int(round(TONE / FS * 65536)) + 32768
    return 10 * np.log10(np.max(np.abs(f[k - 20:k + 21]) ** 2) + 1e-12)


# 1. now: one iio_readdev process per capture
t = []
for _ in range(5):
    t0 = time.time()
    subprocess.run(["iio_readdev", "-u", URI, "-b", str(N), "-s", str(N), "cf-ad9361-lpc",
                    "voltage0", "voltage1", "voltage2", "voltage3"], check=True, capture_output=True)
    t.append(time.time() - t0)
print(f"iio_readdev: {np.median(t)*1e3:.0f} ms per capture")

# 2. persistent buffer
ctx = iio.Context(URI)
dev = ctx.find_device('cf-ad9361-lpc')
for c in dev.channels:
    if not c.output and c.id in ('voltage0', 'voltage1', 'voltage2', 'voltage3'):
        c.enabled = True
dev.set_kernel_buffers_count(KB)
buf = iio.Buffer(dev, N, False)


def grab():
    buf.refill()
    d = np.frombuffer(buf.read(), np.int16).reshape(-1, 4).astype(np.float32) / 2048
    return d[:, 0] + 1j * d[:, 1]


grab()
t = []
for _ in range(10):
    t0 = time.time()
    x = grab()
    t.append(time.time() - t0)
print(f"buffer refill+read (kbufs {KB}): {np.median(t)*1e3:.0f} ms per capture, ideal {N/FS*1e3:.0f} ms")
t0 = time.time()
for _ in range(10):
    tone_db(grab())
print(f"refill + tone maths: {(time.time()-t0)/10*1e3:.0f} ms")

# 3. freshness: flip the switch, print the tone level of the next refills
req = gpiod.request_lines('/dev/gpiochip0', consumer='fast_cap_test',
                          config={PIN: gpiod.LineSettings(direction=Direction.OUTPUT, output_value=Value.INACTIVE)})
for lv in (1, 0, 1, 0):
    req.set_value(PIN, Value.ACTIVE if lv else Value.INACTIVE)
    print(f"CTRL={lv}:", ' '.join(f"{tone_db(grab()):6.1f}" for _ in range(KB + 3)))
req.release()
