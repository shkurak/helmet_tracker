"""HackRF as a CW source that stays on and retunes in place, through libhackrf (ctypes, no extra packages).

Restarting hackrf_transfer for every frequency cost 2-5 s; hackrf_set_freq while streaming takes milliseconds.
The HackRF is tuned --offset (250 kHz) below the requested frequency and streams a complex tone at +offset
(amplitude 127), so the tone lands exactly on the requested frequency. The HackRF's own LO leakage, which shows even
before the stream starts or when it stalls, stays 250 kHz away and cannot be mistaken for the tone (with a plain DC
stream it sat on the same frequency, 45 dB down, and passed for a weak tone once). The antenna-port bias tee is
always off. The RF amp (about +10 dB at 5.8 GHz) stays off unless set_level(..., amp=True) is called, which only
belongs behind attenuators (chain_compare.py --amp-txgains). set_level changes gain and amp while streaming and
always lowers first, so a step never overshoots both settings. The level is applied again after every (re)start, and
close() switches the amp off before letting go, in case the HackRF keeps it for the next program (hackrf_transfer only
sets the amp when given -a).

  with HackRFCW(txgain=27) as h:
      h.tune(5820e6)
      h.set_level(30, amp=False)
"""
import ctypes
import ctypes.util
import time

import numpy as np


class _Transfer(ctypes.Structure):
    _fields_ = [("device", ctypes.c_void_p), ("buffer", ctypes.POINTER(ctypes.c_uint8)),
                ("buffer_length", ctypes.c_int), ("valid_length", ctypes.c_int),
                ("rx_ctx", ctypes.c_void_p), ("tx_ctx", ctypes.c_void_p)]


_CB = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.POINTER(_Transfer))
_lib = ctypes.CDLL(ctypes.util.find_library("hackrf") or "libhackrf.so.0")
_lib.hackrf_error_name.restype = ctypes.c_char_p
_lib.hackrf_set_sample_rate.argtypes = (ctypes.c_void_p, ctypes.c_double)
_lib.hackrf_set_freq.argtypes = (ctypes.c_void_p, ctypes.c_uint64)
for _f in ("hackrf_set_amp_enable", "hackrf_set_antenna_enable"):
    getattr(_lib, _f).argtypes = (ctypes.c_void_p, ctypes.c_uint8)
_lib.hackrf_set_txvga_gain.argtypes = (ctypes.c_void_p, ctypes.c_uint32)
_lib.hackrf_start_tx.argtypes = (ctypes.c_void_p, _CB, ctypes.c_void_p)
for _f in ("hackrf_stop_tx", "hackrf_close", "hackrf_is_streaming"):
    getattr(_lib, _f).argtypes = (ctypes.c_void_p,)


def _check(rc, what):
    if rc != 0:
        raise RuntimeError(f"{what}: {_lib.hackrf_error_name(rc).decode()} ({rc})")


class HackRFCW:
    def __init__(self, txgain, rate=2e6, offset=250e3):
        if not 0 <= txgain <= 47:
            raise ValueError("txgain must be 0-47")
        period = rate / offset
        if period != int(period):
            raise ValueError("rate / offset must be a whole number of samples")
        self.txgain, self.amp, self.rate, self.offset, self.dev, self.freq = txgain, False, rate, offset, None, None
        z = 127 * np.exp(2j * np.pi * np.arange(int(period)) / period)
        iq = np.empty(2 * len(z), np.int8)
        iq[0::2], iq[1::2] = np.round(z.real), np.round(z.imag)
        self._period = iq.tobytes()  # one cycle; buffers hold whole cycles, so there is no seam
        self._pattern = None
        self._cb = _CB(self._fill)  # keep a reference, or ctypes frees it while libusb still calls it
        _check(_lib.hackrf_init(), "hackrf_init")
        dev = ctypes.c_void_p()
        _check(_lib.hackrf_open(ctypes.byref(dev)), "hackrf_open")
        self.dev = dev
        _check(_lib.hackrf_set_amp_enable(dev, 0), "amp off")
        _check(_lib.hackrf_set_antenna_enable(dev, 0), "bias tee off")
        _check(_lib.hackrf_set_sample_rate(dev, rate), "sample rate")
        _check(_lib.hackrf_set_txvga_gain(dev, txgain), "txvga gain")

    def _fill(self, t):
        t = t.contents
        n = t.buffer_length
        if self._pattern is None or len(self._pattern) != n:
            self._pattern = ctypes.create_string_buffer(self._period * (n // len(self._period)), n)  # 256 KiB / 16 B
        ctypes.memmove(t.buffer, self._pattern, n)
        t.valid_length = n
        return 0

    def tune(self, f_hz):
        """Tone to f_hz (the HackRF LO goes to f_hz - offset); starts streaming on the first call."""
        _check(_lib.hackrf_set_freq(self.dev, int(round(f_hz - self.offset))), "set_freq")
        self.freq = f_hz
        if _lib.hackrf_is_streaming(self.dev) != 1:  # HACKRF_TRUE
            _check(_lib.hackrf_start_tx(self.dev, self._cb, None), "start_tx")
            self.set_level(self.txgain, self.amp)  # the firmware may drop the amp when streaming stops and starts
            # For the first ~0.3 s only a faint carrier leaks out (-45 dB, 15 dB over the noise), enough to pass
            # for a weak tone. Retunes while streaming are immediate.
            time.sleep(0.5)

    def set_level(self, txgain, amp=False):
        """TX VGA gain 0-47 and the RF amp, while streaming. Whichever setting goes down is changed first."""
        if not 0 <= txgain <= 47:
            raise ValueError("txgain must be 0-47")
        if not amp:
            _check(_lib.hackrf_set_amp_enable(self.dev, 0), "amp off")
        _check(_lib.hackrf_set_txvga_gain(self.dev, int(txgain)), "txvga gain")
        if amp:
            _check(_lib.hackrf_set_amp_enable(self.dev, 1), "amp on")
        self.txgain, self.amp = int(txgain), bool(amp)

    def restart(self):
        """Stop and start streaming at the current frequency (for when it streams but does not radiate)."""
        _lib.hackrf_stop_tx(self.dev)
        self.tune(self.freq)

    def close(self):
        if self.dev is not None:
            _lib.hackrf_set_amp_enable(self.dev, 0)
            _lib.hackrf_stop_tx(self.dev)
            _lib.hackrf_close(self.dev)
            _lib.hackrf_exit()
            self.dev = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
