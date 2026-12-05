#!/usr/bin/env python3
"""UDP client and pipelined RF-switch driver for the PlutoSky R2 `pluto_snr` daemon.

Protocol matches `src/pluto_snr/pluto_snr.c` (little-endian, UDP port 5800):
- Request  (28 B, '<IIBBHQiI'): magic, seq, cmd, ant_id, nfft, freq_hz, gain_db, n_samples
- Reply    (48 B, '<IIBBhffffIIfff'): magic, seq, cmd, ant_id, status, band_db, noise_db,
                                      snr_db, peak, cap_us, dsp_us, contrast, cfo_hz, cp_p1
- CMD_SPEC reply (336 B): 48 B header + 72 float32 linear mean PSD bins over [-9, +9] MHz
  (250 kHz per bin); header.contrast carries steady_frac (0..1).

When `CMD_FLAG_DMA_ACK` (0x80) is ORed into `cmd`, Pluto Core 0 sends a `CMD_DMA_DONE` (5)
reply immediately after `iio_buffer_refill()` finishes, before Core 1 runs NEON DSP.
`capture_batch(..., pipelined=True)` waits for `CMD_DMA_DONE` before switching the Pi GPIO
(HMC7992 A/B), achieving full 2-core DMA/DSP overlap with zero risk of mid-capture switching.
"""
import socket
import struct
import time

import numpy as np

PSNR_MAGIC = 0x50534E52
CMD_FPV = 1
CMD_MAVIC = 2
CMD_PING = 3
CMD_SET_ONLY = 4
CMD_DMA_DONE = 5
CMD_SPEC = 6
CMD_FPV_OFF = 7
CMD_FPV_OFF_NEG = 8
CMD_FLAG_DMA_ACK = 0x80

FPV_LO_OFFSET_MHZ = 4.0  # LO = fc + 4 MHz -> FPV carrier at -4 MHz (dodges Pluto DC notch)

SPEC_BINS = 72
SPEC_HALF_MHZ = 9.0
SPEC_BW_MHZ = 0.25

REQ_STRUCT = struct.Struct('<IIBBHQiI')
REP_STRUCT = struct.Struct('<IIBBhffffIIfff')
SPEC_STRUCT = struct.Struct(f'<{SPEC_BINS}f')
SPEC_REP_SIZE = REP_STRUCT.size + SPEC_STRUCT.size


def _unpack_reply(data):
    """Parse a UDP reply packet into a dict, or None if malformed."""
    if len(data) < REP_STRUCT.size:
        return None
    vals = REP_STRUCT.unpack_from(data, 0)
    if vals[0] != PSNR_MAGIC:
        return None
    rep = dict(
        seq=vals[1],
        cmd=vals[2],
        ant_id=vals[3],
        status=vals[4],
        band_db=vals[5],
        noise_db=vals[6],
        snr_db=vals[7],
        peak=vals[8],
        cap_us=vals[9],
        dsp_us=vals[10],
        contrast=vals[11],
        cfo_hz=vals[12],
        cp_p1=vals[13],
    )
    if rep['cmd'] == CMD_SPEC and len(data) >= SPEC_REP_SIZE:
        rep['spec'] = np.frombuffer(data, dtype='<f4', count=SPEC_BINS, offset=REP_STRUCT.size).astype(np.float64)
    return rep


def slice_spec_for_bins(spec72, bins):
    """Slice 72-bin [-9, +9] MHz spectrum from CMD_SPEC to match `band_scan.Bins(half)`."""
    half = bins.nb * SPEC_BW_MHZ / 2.0
    start = int(round((SPEC_HALF_MHZ - half) / SPEC_BW_MHZ))
    if start < 0 or start + bins.nb > SPEC_BINS:
        raise ValueError(f'bins.nb={bins.nb} exceeds CMD_SPEC [-9,+9] MHz coverage')
    return spec72[start:start + bins.nb].copy()


class PlutoSnrClient:
    """Persistent UDP client for `pluto_snr` running on PlutoSky R2 (192.168.2.1:5800)."""

    def __init__(self, host='192.168.2.1', port=5800, timeout=1.5):
        self.addr = (host, int(port))
        self.timeout = float(timeout)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(self.timeout)
        self._seq = 0
        self.cur_gain = None
        self.cur_fc_hz = None

    def close(self):
        if self.sock:
            self.sock.close()
            self.sock = None

    def _next_seq(self):
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        if self._seq == 0:
            self._seq = 1
        return self._seq

    def _drain_stale(self):
        """Discard any leftover late UDP packets before starting a new transaction."""
        self.sock.setblocking(False)
        try:
            while True:
                self.sock.recvfrom(2048)
        except BlockingIOError:
            pass
        finally:
            self.sock.settimeout(self.timeout)

    def _send(self, seq, cmd, ant_id=0, nfft=512, freq_hz=0, gain_db=-1, n_samples=0):
        pkt = REQ_STRUCT.pack(
            PSNR_MAGIC, seq, cmd & 0xFF, ant_id & 0xFF,
            int(nfft), int(freq_hz), int(gain_db), int(n_samples),
        )
        self.sock.sendto(pkt, self.addr)

    def _recv_one(self, deadline):
        rem = deadline - time.monotonic()
        if rem <= 0:
            raise TimeoutError(f'pluto_snr UDP timeout ({self.addr[0]}:{self.addr[1]})')
        self.sock.settimeout(rem)
        try:
            data, _ = self.sock.recvfrom(2048)
        except socket.timeout as e:
            raise TimeoutError(f'pluto_snr UDP timeout ({self.addr[0]}:{self.addr[1]})') from e
        return _unpack_reply(data)

    def ping(self):
        """Check daemon reachability; returns RTT in ms."""
        self._drain_stale()
        seq = self._next_seq()
        t0 = time.monotonic()
        self._send(seq, CMD_PING)
        deadline = t0 + self.timeout
        while True:
            rep = self._recv_one(deadline)
            if rep and rep['seq'] == seq and rep['cmd'] == CMD_PING:
                if rep['status'] != 0:
                    raise RuntimeError(f"pluto_snr ping error {rep['status']}")
                return (time.monotonic() - t0) * 1e3

    def set_config(self, fc_mhz=None, gain_db=None, n_samples=0):
        """Apply RX LO frequency, RX1 manual gain, and/or buffer size without capturing."""
        self._drain_stale()
        seq = self._next_seq()
        f_hz = int(round(fc_mhz * 1e6)) if fc_mhz is not None else 0
        g_db = int(gain_db) if gain_db is not None else -1
        self._send(seq, CMD_SET_ONLY, freq_hz=f_hz, gain_db=g_db, n_samples=int(n_samples or 0))
        deadline = time.monotonic() + self.timeout
        while True:
            rep = self._recv_one(deadline)
            if rep and rep['seq'] == seq and rep['cmd'] == CMD_SET_ONLY:
                if rep['status'] != 0:
                    raise RuntimeError(f"pluto_snr set_config error {rep['status']}")
                if f_hz:
                    self.cur_fc_hz = f_hz
                if g_db >= 0:
                    self.cur_gain = g_db
                return rep

    def capture_one(self, cmd, fc_mhz=None, gain_db=None, n_samples=0, nfft=512, ant_id=0):
        """Sequential single capture on Pluto RX1."""
        self._drain_stale()
        seq = self._next_seq()
        f_hz = int(round(fc_mhz * 1e6)) if fc_mhz is not None else 0
        g_db = int(gain_db) if gain_db is not None else -1
        self._send(seq, cmd & 0x7F, ant_id=ant_id, nfft=nfft, freq_hz=f_hz, gain_db=g_db, n_samples=int(n_samples or 0))
        deadline = time.monotonic() + self.timeout
        while True:
            rep = self._recv_one(deadline)
            if rep and rep['seq'] == seq and rep['cmd'] == (cmd & 0x7F):
                if rep['status'] != 0:
                    raise RuntimeError(f"pluto_snr capture error {rep['status']}")
                if f_hz:
                    self.cur_fc_hz = f_hz
                if g_db >= 0:
                    self.cur_gain = g_db
                return rep

    def capture_batch(self, ant_names, select_fn, cmd, fc_mhz=None, gain_db=None,
                      n_samples=0, nfft=512, pipelined=True, imu_fn=None):
        """Capture a sequence of antennas, safely overlapping Pi GPIO switching + Core 0 DMA + Core 1 DSP.

        When `pipelined=True`, each request asks Pluto Core 0 for an immediate `CMD_DMA_DONE` ACK right
        after `iio_buffer_refill()`. `select_fn(next_ant)` is called only after the previous capture's
        DMA has finished, while Core 1 is running NEON DSP on the previous capture in parallel.

        Returns a list of reply dicts in the exact order of `ant_names`, each augmented with:
            ant, t_cap (monotonic midpoint), imu0, imu1.
        """
        base_cmd = cmd & 0x7F
        f_hz = int(round(fc_mhz * 1e6)) if fc_mhz is not None else 0
        g_db = int(gain_db) if gain_db is not None else -1
        ns = int(n_samples or 0)

        if not pipelined or len(ant_names) <= 1:
            out = []
            for idx, name in enumerate(ant_names):
                if select_fn is not None:
                    select_fn(name)
                h0 = imu_fn() if imu_fn else None
                t0 = time.monotonic()
                rep = self.capture_one(base_cmd, fc_mhz=fc_mhz if idx == 0 else None,
                                       gain_db=gain_db if idx == 0 else None,
                                       n_samples=ns, nfft=nfft, ant_id=idx)
                t1 = time.monotonic()
                h1 = imu_fn() if imu_fn else None
                rep['ant'] = name
                rep['t_cap'] = 0.5 * (t0 + t1)
                rep['slot_ms'] = round((t1 - t0) * 1e3, 2)
                rep['imu0'] = h0
                rep['imu1'] = h1
                out.append(rep)
            return out

        self._drain_stale()
        seqs = []
        meta = {}        # seq -> dict(ant, t0, t1, imu0, imu1, dma_done)
        results = {}     # seq -> final DSP rep
        deadline = time.monotonic() + self.timeout + 0.05 * len(ant_names)

        def _pump_until_dma_done(wait_seq):
            while not meta[wait_seq]['dma_done'] and wait_seq not in results:
                rep = self._recv_one(deadline)
                if not rep or rep['seq'] not in meta:
                    continue
                s = rep['seq']
                if rep['cmd'] == CMD_DMA_DONE:
                    meta[s]['dma_done'] = True
                    meta[s]['t1'] = time.monotonic()
                    meta[s]['imu1'] = imu_fn() if imu_fn else None
                    if rep['status'] != 0:
                        raise RuntimeError(f"pluto_snr DMA error {rep['status']}")
                elif rep['cmd'] == base_cmd:
                    if not meta[s]['dma_done']:
                        meta[s]['dma_done'] = True
                        meta[s]['t1'] = time.monotonic()
                        meta[s]['imu1'] = imu_fn() if imu_fn else None
                    if rep['status'] != 0:
                        raise RuntimeError(f"pluto_snr DSP error {rep['status']}")
                    results[s] = rep

        prev_seq = None
        for idx, name in enumerate(ant_names):
            if prev_seq is not None:
                _pump_until_dma_done(prev_seq)
            if select_fn is not None:
                select_fn(name)
            seq = self._next_seq()
            h0 = imu_fn() if imu_fn else None
            t0 = time.monotonic()
            meta[seq] = dict(ant=name, t0=t0, t1=t0, imu0=h0, imu1=None, dma_done=False)
            seqs.append(seq)
            self._send(
                seq, base_cmd | CMD_FLAG_DMA_ACK, ant_id=idx, nfft=nfft,
                freq_hz=f_hz if idx == 0 else 0,
                gain_db=g_db if idx == 0 else -1,
                n_samples=ns,
            )
            prev_seq = seq

        if prev_seq is not None:
            _pump_until_dma_done(prev_seq)

        while len(results) < len(seqs):
            rep = self._recv_one(deadline)
            if not rep or rep['seq'] not in meta:
                continue
            s = rep['seq']
            if rep['cmd'] == CMD_DMA_DONE:
                if not meta[s]['dma_done']:
                    meta[s]['dma_done'] = True
                    meta[s]['t1'] = time.monotonic()
                    meta[s]['imu1'] = imu_fn() if imu_fn else None
            elif rep['cmd'] == base_cmd:
                if rep['status'] != 0:
                    raise RuntimeError(f"pluto_snr DSP error {rep['status']}")
                results[s] = rep

        if f_hz:
            self.cur_fc_hz = f_hz
        if g_db >= 0:
            self.cur_gain = g_db

        out = []
        for s in seqs:
            r = results[s]
            m = meta[s]
            r['ant'] = m['ant']
            r['t_cap'] = 0.5 * (m['t0'] + m['t1'])
            r['slot_ms'] = round((m['t1'] - m['t0']) * 1e3, 2)
            r['imu0'] = m['imu0']
            r['imu1'] = m['imu1']
            out.append(r)
        return out


class PlutoSnrScanRx:
    """Fast `pluto_snr` receiver backend for `band_scan` and `head_app scan`.

    Runs band sweeps (`CMD_SPEC`), FPV dwells (`CMD_SPEC` with `steady`), Mavic dwells (`CMD_MAVIC`),
    and lock bursts (`CMD_FPV` / `CMD_MAVIC`) entirely on the PlutoSky R2 without transferring raw IQ
    over USB 2.0. Tracks peak amplitude across every capture so `AutoGain` works identically.
    """
    apart = True

    def __init__(self, client, ants=None, n_sweep=240000, nfft_sweep=512,
                 sweep_ants=('az0', 'az1'), pipelined=True, gain=56):
        self.client = client
        self.ants = ants
        self.n_sweep = int(n_sweep)
        self.nfft_sweep = int(nfft_sweep)
        self.sweep_ants = tuple(sweep_ants)
        self.pipelined = bool(pipelined)
        self.gain = int(gain)
        self.peak = 0.0

    def _select(self, name):
        if self.ants is not None:
            self.ants.select(name)

    def _track_peaks(self, reps):
        for r in reps:
            if r['peak'] > self.peak:
                self.peak = float(r['peak'])
        return reps

    def set_gain(self, g):
        self.gain = int(g)
        self.client.set_config(gain_db=self.gain)

    def check(self):
        self.client.ping()

    def sweep_step(self, fc_mhz, bins):
        """Capture `sweep_ants` at `fc_mhz` using `CMD_SPEC`; return list of binned spectra."""
        reps = self._track_peaks(self.client.capture_batch(
            self.sweep_ants, self._select, CMD_SPEC, fc_mhz=fc_mhz, gain_db=self.gain,
            n_samples=self.n_sweep, nfft=self.nfft_sweep, pipelined=self.pipelined,
        ))
        return [slice_spec_for_bins(r['spec'], bins) for r in reps]

    def dwell_fpv(self, fc_mhz, bins):
        """Dwell on an FPV candidate via `CMD_SPEC`; returns per-antenna spec + band SNR + steady."""
        reps = self._track_peaks(self.client.capture_batch(
            self.sweep_ants, self._select, CMD_SPEC, fc_mhz=fc_mhz, gain_db=self.gain,
            n_samples=self.n_sweep, nfft=self.nfft_sweep, pipelined=self.pipelined,
        ))
        return [
            dict(
                spec=slice_spec_for_bins(r['spec'], bins),
                band_snr=float(r['snr_db']),
                steady=float(r['contrast']),
                peak=float(r['peak']),
            )
            for r in reps
        ]

    def dwell_mavic(self, fc_mhz, bins):
        """Dwell on a wideband/Mavic candidate via `CMD_MAVIC` (+ `CMD_SPEC` for floor-relative level)."""
        cp_reps = self._track_peaks(self.client.capture_batch(
            self.sweep_ants, self._select, CMD_MAVIC, fc_mhz=fc_mhz, gain_db=self.gain,
            n_samples=self.n_sweep, pipelined=self.pipelined,
        ))
        sp_reps = self._track_peaks(self.client.capture_batch(
            self.sweep_ants, self._select, CMD_SPEC, fc_mhz=fc_mhz, gain_db=self.gain,
            n_samples=self.n_sweep, nfft=self.nfft_sweep, pipelined=self.pipelined,
        ))
        return [
            dict(
                contrast=float(c['contrast']),
                cfo_hz=float(c['cfo_hz']),
                snr1=float(c['snr_db']),
                p1=float(c['cp_p1']),
                spec=slice_spec_for_bins(s['spec'], bins),
            )
            for c, s in zip(cp_reps, sp_reps)
        ]

    def lock_burst(self, ant_names, kind, fc_mhz, n_samples, nfft=512, imu_fn=None, fpv_offset_mhz=FPV_LO_OFFSET_MHZ):
        """Capture a pipelined burst of antennas in lock mode (`CMD_FPV_OFF` / `CMD_FPV_OFF_NEG` / `CMD_FPV` / `CMD_MAVIC`).

        For analog FPV, `fpv_offset_mhz > 0` (default +4.0) tunes Pluto LO to `fc + abs(off)` with `CMD_FPV_OFF`
        (carrier at -4 MHz, noise +3.5..+9.0 MHz); `fpv_offset_mhz < 0` (-4.0) tunes LO to `fc - abs(off)` with
        `CMD_FPV_OFF_NEG` (carrier at +4 MHz, noise -9.0..-3.5 MHz), dodging upper-adjacent interferers.
        """
        if kind == 'fpv' and fpv_offset_mhz > 0:
            cmd = CMD_FPV_OFF
            tune_fc = float(fc_mhz) + abs(float(fpv_offset_mhz))
        elif kind == 'fpv' and fpv_offset_mhz < 0:
            cmd = CMD_FPV_OFF_NEG
            tune_fc = float(fc_mhz) - abs(float(fpv_offset_mhz))
        elif kind == 'fpv':
            cmd = CMD_FPV
            tune_fc = float(fc_mhz)
        else:
            cmd = CMD_MAVIC
            tune_fc = float(fc_mhz)
        return self._track_peaks(self.client.capture_batch(
            ant_names, self._select, cmd, fc_mhz=tune_fc, gain_db=self.gain,
            n_samples=n_samples, nfft=nfft, pipelined=self.pipelined, imu_fn=imu_fn,
        ))
