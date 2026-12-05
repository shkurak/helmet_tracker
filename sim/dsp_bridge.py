"""Direct ctypes bridge to the exact compiled C DSP in src/pluto_snr/pluto_snr.c."""
from __future__ import annotations

import ctypes
import subprocess
import threading
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SRC_C = ROOT / "src" / "pluto_snr" / "pluto_snr.c"
SO_PATH = Path(__file__).resolve().parent / "__pycache__" / "libpluto_snr_dsp.so"

CMD_FPV = 1
CMD_MAVIC = 2
CMD_SPEC = 6
CMD_FPV_OFF = 7
CMD_FPV_OFF_NEG = 8
SPEC_BINS = 72


def ensure_dsp_lib(force_rebuild: bool = False) -> Path:
    """Compile libpluto_snr_dsp.so from src/pluto_snr/pluto_snr.c if missing or stale."""
    SO_PATH.parent.mkdir(parents=True, exist_ok=True)
    need = force_rebuild or not SO_PATH.exists() or SO_PATH.stat().st_mtime < SRC_C.stat().st_mtime
    if need:
        cmd = [
            "gcc", "-O3", "-shared", "-fPIC", "-DPSNR_SHARED_LIB",
            "-Wall", "-Wextra", "-Wno-unused-function",
            str(SRC_C), "-lm", "-lpthread", "-ldl", "-o", str(SO_PATH),
        ]
        subprocess.run(cmd, check=True)
    return SO_PATH


class PlutoDspC:
    """Runs the exact pluto_snr.c dsp_run_job() on int16 I/Q buffers via ctypes."""

    def __init__(self, force_rebuild: bool = False):
        so = ensure_dsp_lib(force_rebuild=force_rebuild)
        self._lib = ctypes.CDLL(str(so))
        self._fn = self._lib.psnr_lib_run
        self._fn.argtypes = [
            ctypes.c_uint8,
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_int16),
            ctypes.c_int,
            ctypes.c_float,
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        self._fn.restype = ctypes.c_int
        self._out8 = np.zeros(8, dtype=np.float32)
        self._spec = np.zeros(SPEC_BINS, dtype=np.float32)
        self._lock = threading.Lock()

    def run(self, iq_i16: np.ndarray, cmd: int, nfft: int = 512, inv_scale: float = 1.0 / 2048.0) -> dict:
        """Run exact C DSP on interleaved int16 I/Q (shape (N, 2) or (2*N,))."""
        arr = np.ascontiguousarray(iq_i16, dtype=np.int16)
        if arr.ndim == 2 and arr.shape[1] == 2:
            n_samples = int(arr.shape[0])
        elif arr.ndim == 1 and (arr.size % 2 == 0):
            n_samples = int(arr.size // 2)
        else:
            raise ValueError(f"Expected int16 (N, 2) or (2*N,), got shape {arr.shape}")

        with self._lock:
            ptr_iq = arr.ctypes.data_as(ctypes.POINTER(ctypes.c_int16))
            ptr_out = self._out8.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
            ptr_spec = (
                self._spec.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                if (cmd & 0x7F) == CMD_SPEC else ctypes.POINTER(ctypes.c_float)()
            )
            rc = self._fn(int(cmd), int(nfft), ptr_iq, n_samples, float(inv_scale), ptr_out, ptr_spec)
            if rc != 0:
                raise RuntimeError(f"psnr_lib_run failed with rc={rc} (n_samples={n_samples})")

            res = {
                "band_db": float(self._out8[0]),
                "noise_db": float(self._out8[1]),
                "snr_db": float(self._out8[2]),
                "peak": float(self._out8[3]),
                "contrast": float(self._out8[4]),
                "cfo_hz": float(self._out8[5]),
                "cp_p1": float(self._out8[6]),
                "dsp_us": int(self._out8[7]),
            }
            if (cmd & 0x7F) == CMD_SPEC:
                res["spec"] = self._spec.copy()
            return res

    def fpv(self, iq_i16: np.ndarray, nfft: int = 512, offset_lo: bool | float = False) -> dict:
        if offset_lo < 0:
            cmd = CMD_FPV_OFF_NEG
        elif offset_lo:
            cmd = CMD_FPV_OFF
        else:
            cmd = CMD_FPV
        return self.run(iq_i16, cmd, nfft=nfft)

    def spec(self, iq_i16: np.ndarray, nfft: int = 512) -> dict:
        return self.run(iq_i16, CMD_SPEC, nfft=nfft)

    def mavic(self, iq_i16: np.ndarray) -> dict:
        return self.run(iq_i16, CMD_MAVIC, nfft=512)
