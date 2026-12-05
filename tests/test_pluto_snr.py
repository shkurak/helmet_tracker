"""Offline unit tests for src/pluto_snr/client.py, CMD_SPEC, pipelined DMA_DONE handshake, and band_scan integration."""
import json
import socket
import struct
import subprocess
import sys
import threading
import time
import types
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import band_scan as bs
import head_app
from pluto_snr import client as psc


class _MockPlutoSnrServer:
    """Local UDP mock implementing pluto_snr.c protocol (CMD_PING, CMD_SET_ONLY, CMD_FPV, CMD_MAVIC, CMD_SPEC, DMA_DONE)."""

    def __init__(self, dsp_delay_s=0.008, spec_fn=None, cp_fn=None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]
        self.dsp_delay_s = dsp_delay_s
        self.spec_fn = spec_fn
        self.cp_fn = cp_fn
        self.stop_ev = threading.Event()
        self.events = []
        self.gain = 56
        self.fc_hz = 5806_000_000
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def _send_delayed(self, peer, payload, delay_s):
        if delay_s > 0:
            time.sleep(delay_s)
        self.sock.sendto(payload, peer)

    def _run(self):
        while not self.stop_ev.is_set():
            try:
                data, peer = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(data) < psc.REQ_STRUCT.size:
                continue
            magic, seq, cmd, ant_id, nfft, freq_hz, gain_db, n_samp = psc.REQ_STRUCT.unpack_from(data, 0)
            if magic != psc.PSNR_MAGIC:
                continue
            base_cmd = cmd & 0x7F
            want_ack = bool(cmd & psc.CMD_FLAG_DMA_ACK)
            if freq_hz > 0:
                self.fc_hz = freq_hz
            if gain_db >= 0:
                self.gain = gain_db

            if base_cmd in (psc.CMD_PING, psc.CMD_SET_ONLY):
                rep = psc.REP_STRUCT.pack(
                    psc.PSNR_MAGIC, seq, base_cmd, ant_id, 0,
                    0.0, 0.0, 0.0, 0.0, 0, 0, 0.0, 0.0, 0.0,
                )
                self.sock.sendto(rep, peer)
                continue

            # Simulate DMA completion
            self.events.append(("dma_done", seq, ant_id))
            if want_ack:
                ack = psc.REP_STRUCT.pack(
                    psc.PSNR_MAGIC, seq, psc.CMD_DMA_DONE, ant_id, 0,
                    0.0, 0.0, 0.0, 0.0, 1040, 0, 0.0, 0.0, 0.0,
                )
                self.sock.sendto(ack, peer)

            # Build DSP reply asynchronously (modeling Core 1 running in parallel with Core 0)
            if base_cmd == psc.CMD_SPEC:
                if self.spec_fn is not None:
                    snr_db, steady, peak, spec72 = self.spec_fn(self.fc_hz / 1e6, ant_id)
                else:
                    snr_db, steady, peak = 15.0 + ant_id, 1.0, 0.12
                    spec72 = np.full(psc.SPEC_BINS, 1e-4, dtype=np.float32)
                hdr = psc.REP_STRUCT.pack(
                    psc.PSNR_MAGIC, seq, base_cmd, ant_id, 0,
                    -20.0, -35.0, float(snr_db), float(peak), 12040, 28000, float(steady), 0.0, 0.0,
                )
                pkt = hdr + psc.SPEC_STRUCT.pack(*[float(v) for v in spec72])
            elif base_cmd == psc.CMD_MAVIC:
                if self.cp_fn is not None:
                    contrast, cfo, snr_db, cp_p1, peak = self.cp_fn(self.fc_hz / 1e6, ant_id)
                else:
                    contrast, cfo, snr_db, cp_p1, peak = 25.0, 1200.0, 10.0, -10.0 + ant_id, 0.25
                pkt = psc.REP_STRUCT.pack(
                    psc.PSNR_MAGIC, seq, base_cmd, ant_id, 0,
                    0.0, 0.0, float(snr_db), float(peak), 12040, 22000,
                    float(contrast), float(cfo), float(cp_p1),
                )
            else:
                snr_db = 20.0 + ant_id * 2.0
                pkt = psc.REP_STRUCT.pack(
                    psc.PSNR_MAGIC, seq, base_cmd, ant_id, 0,
                    -18.0 + ant_id * 2.0, -38.0, snr_db, 0.18, 1040, 1800, 0.0, 0.0, 0.0,
                )

            threading.Thread(target=self._send_delayed, args=(peer, pkt, self.dsp_delay_s), daemon=True).start()

    def close(self):
        self.stop_ev.set()
        self._th.join(timeout=1.0)
        self.sock.close()


class TestPlutoSnrClient(unittest.TestCase):
    def test_pipelined_dma_done_switch_safety_and_ordering(self):
        """select_fn(next_ant) MUST happen strictly AFTER DMA_DONE of prev_ant, while overlapping DSP."""
        srv = _MockPlutoSnrServer(dsp_delay_s=0.015)
        cli = psc.PlutoSnrClient("127.0.0.1", srv.port, timeout=1.0)
        try:
            rtt = cli.ping()
            self.assertGreaterEqual(rtt, 0.0)

            trace = []

            def select_fn(name):
                trace.append(("select", name, len(srv.events)))

            ants = ["az0", "c", "az1", "el"] * 2
            t0 = time.monotonic()
            reps = cli.capture_batch(
                ants, select_fn, psc.CMD_FPV, fc_mhz=5806.0, gain_db=50,
                n_samples=20000, nfft=512, pipelined=True,
            )
            wall = time.monotonic() - t0

            self.assertEqual([r["ant"] for r in reps], ants)
            self.assertEqual(len(trace), len(ants))
            # For every capture i > 0, at least i DMA_DONE events must already have occurred before switching
            for i, (_, name, n_dma) in enumerate(trace):
                self.assertEqual(name, ants[i])
                self.assertGreaterEqual(n_dma, i, f"switched to {name} before previous DMA finished!")
            # Verify overlap: 8 captures x 15 ms sequential DSP would take >= 120 ms; pipelined finishes much faster
            self.assertLess(wall, 0.09, f"pipelined batch took {wall*1e3:.1f} ms (expected DMA/DSP overlap)")
        finally:
            cli.close()
            srv.close()

    def test_scan_rx_band_sweep_and_find_fpv_and_mavic(self):
        """PlutoSnrScanRx integrates cleanly with band_scan.sweep(), band_scan.find(), and AutoGain."""
        f_bins = -psc.SPEC_HALF_MHZ + psc.SPEC_BW_MHZ * (np.arange(psc.SPEC_BINS) + 0.5)

        def spec_fn(fc_mhz, ant_id):
            spec = np.full(psc.SPEC_BINS, 1e-4, dtype=np.float32)
            # Synthetic narrow FPV peak at 5806.75 MHz (+3 dB on ant 0 vs ant 1)
            f_abs = fc_mhz + f_bins
            fpv_gain = 2.0 if ant_id == 0 else 1.0
            spec += (fpv_gain * 5e-3 * np.exp(-0.5 * ((f_abs - 5806.75) / 0.8) ** 2)).astype(np.float32)
            # Synthetic 16 MHz flat Mavic plateau centered at 5780.6 MHz
            mav_mask = np.abs(f_abs - 5780.6) <= 7.0
            spec[mav_mask] += 3e-3
            snr = 18.0 if abs(fc_mhz - 5806.0) < 3.0 else 2.0
            return snr, 1.0, 0.62 if ant_id == 0 else 0.30, spec

        def cp_fn(fc_mhz, ant_id):
            if abs(fc_mhz - 5780.0) < 10.0:
                return 18.0, 950.0, 11.0, (-8.0 if ant_id == 0 else -11.0), 0.22
            return 2.0, 0.0, -5.0, -30.0, 0.10

        srv = _MockPlutoSnrServer(dsp_delay_s=0.001, spec_fn=spec_fn, cp_fn=cp_fn)
        cli = psc.PlutoSnrClient("127.0.0.1", srv.port, timeout=1.0)
        try:
            srx = psc.PlutoSnrScanRx(cli, ants=None, n_sweep=240000, sweep_ants=("az0", "az1"), gain=56)
            agc = head_app.AutoGain(srx, srx, top=56, bottom=0)

            steps = 5640 + 8 + 16 * np.arange(18)
            bins = bs.Bins(8.0)
            f, s, floor, e1, e, P = bs.sweep(agc, steps, bins)
            self.assertEqual(P.shape, (18, 2, bins.nb))

            args = types.SimpleNamespace(thr=0.03, peaky=2.5, cp_thr=5.0, max_src=8)
            srcs, _ = bs.find(agc, args, f, s, e1, e, floor, bins)
            kinds = {r["kind"]: r for r in srcs}
            self.assertIn("fpv", kinds)
            self.assertIn("mav", kinds)
            self.assertEqual(kinds["fpv"]["mhz"], 5806)
            self.assertAlmostEqual(kinds["fpv"]["ddb"], 3.0, delta=0.5)
            self.assertAlmostEqual(kinds["mav"]["mhz"], 5780.0, delta=2.0)
            self.assertAlmostEqual(kinds["mav"]["ddb"], 3.0, delta=0.2)

            # AutoGain saw peak=0.62 (>= 0.5) from Pluto replies -> steps gain down 56 -> 46
            r_agc = agc.adjust()
            self.assertEqual(r_agc["gain"], 56)
            self.assertEqual(r_agc["new"], 46)
            self.assertEqual(srv.gain, 46)
        finally:
            cli.close()
            srv.close()

    def test_host_binary_cmd_spec_matches_band_scan(self):
        """pluto_snr_host --mode spec matches band_scan.Bins.spec and steady() on real FPV capture."""
        exe = ROOT / "src" / "pluto_snr" / "pluto_snr_host"
        cap = ROOT / "captures" / "fpv_2026-11-12" / "E3_500mW_2m_clean17s.cs8"
        if not exe.exists() or not cap.exists():
            self.skipTest("pluto_snr_host or FPV capture not present")
        raw = np.fromfile(cap, np.int8, count=2 * 240000)
        x = ((raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)) / 128.0).astype(np.complex64)
        bins = bs.Bins(8.0)
        ref_spec = bins.spec(x)
        out = json.loads(subprocess.check_output([
            str(exe), "--test-raw", str(cap), "--cs8", "--mode", "spec", "--nsamp", "240000", "--nfft", "512",
        ]))
        c_spec = psc.slice_spec_for_bins(np.array(out["spec"], dtype=np.float64), bins)
        ratio_db = 10.0 * np.log10(c_spec[~bins.dc] / ref_spec[~bins.dc])
        self.assertLess(abs(float(np.median(ratio_db))), 0.3)
        self.assertGreaterEqual(out["contrast"], bs.STEADY)

    def test_offset_lo_fpv_off_mode_and_frequency_tuning(self):
        """lock_burst tunes Pluto to fc + 4 MHz with CMD_FPV_OFF, and pluto_snr_host matches offset-LO band SNR."""
        srv = _MockPlutoSnrServer(dsp_delay_s=0.001)
        cli = psc.PlutoSnrClient("127.0.0.1", srv.port, timeout=1.0)
        try:
            srx = psc.PlutoSnrScanRx(cli, ants=None, gain=50)
            reps = srx.lock_burst(["az0", "c", "az1"] * 3, "fpv", 5806.0, 20000, nfft=512)
            self.assertEqual(len(reps), 9)
            self.assertEqual(srv.fc_hz, 5810_000_000)  # fc + 4.0 MHz
            self.assertTrue(all(r["cmd"] == psc.CMD_FPV_OFF for r in reps))
        finally:
            cli.close()
            srv.close()

        exe = ROOT / "src" / "pluto_snr" / "pluto_snr_host"
        if not exe.exists():
            self.skipTest("pluto_snr_host not built")
        # Synthesize a tone at -4.0 MHz (what an FPV carrier at fc looks like when LO = fc + 4.0 MHz) + white noise
        rng = np.random.default_rng(7)
        n = 20000
        t = np.arange(n, dtype=np.float64) / 20e6
        sig = 0.25 * np.exp(-2j * np.pi * 4.0e6 * t) + 0.02 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
        iq = np.empty(2 * n, dtype=np.int16)
        iq[0::2] = np.clip(np.round(sig.real * 2048.0), -32767, 32767).astype(np.int16)
        iq[1::2] = np.clip(np.round(sig.imag * 2048.0), -32767, 32767).astype(np.int16)
        out = json.loads(subprocess.check_output(
            [str(exe), "--test-raw", "-", "--mode", "fpv_off", "--nfft", "512", "--nsamp", str(n)],
            input=iq.tobytes(),
        ))
        # Tone at -4 MHz must appear strongly inside [-8.5, +0.5] MHz vs clean noise at [+3.5, +9.0] MHz
        self.assertGreater(out["snr_db"], 10.0)
        # Same capture with zero-IF CMD_FPV sees tone at 4 MHz too; now test a tone at -4.0 MHz vs +4.0 MHz
        sig_pos = 0.25 * np.exp(+2j * np.pi * 6.0e6 * t) + 0.02 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
        iq_pos = np.empty(2 * n, dtype=np.int16)
        iq_pos[0::2] = np.clip(np.round(sig_pos.real * 2048.0), -32767, 32767).astype(np.int16)
        iq_pos[1::2] = np.clip(np.round(sig_pos.imag * 2048.0), -32767, 32767).astype(np.int16)
        out_noise = json.loads(subprocess.check_output(
            [str(exe), "--test-raw", "-", "--mode", "fpv_off", "--nfft", "512", "--nsamp", str(n)],
            input=iq_pos.tobytes(),
        ))
        # Tone at +6 MHz is outside [-8.5, +0.5] MHz -> SNR near 0 dB (only noise in band, median ignores tone in noise band)
        self.assertLess(abs(out_noise["snr_db"]), 1.5)

    def test_offset_lo_neg_mode_tuning_and_c_bridge_parity(self):
        """lock_burst tunes Pluto to fc - 4 MHz with CMD_FPV_OFF_NEG, and pluto_snr_host matches PlutoDspC."""
        srv = _MockPlutoSnrServer(dsp_delay_s=0.001)
        cli = psc.PlutoSnrClient("127.0.0.1", srv.port, timeout=1.0)
        try:
            srx = psc.PlutoSnrScanRx(cli, ants=None, gain=50)
            reps = srx.lock_burst(["az0", "c", "az1"] * 3, "fpv", 5806.0, 20000, nfft=512, fpv_offset_mhz=-4.0)
            self.assertEqual(len(reps), 9)
            self.assertEqual(srv.fc_hz, 5802_000_000)  # fc - 4.0 MHz
            self.assertTrue(all(r["cmd"] == psc.CMD_FPV_OFF_NEG for r in reps))
        finally:
            cli.close()
            srv.close()

        exe = ROOT / "src" / "pluto_snr" / "pluto_snr_host"
        if not exe.exists():
            self.skipTest("pluto_snr_host not built")

        from sim.dsp_bridge import CMD_FPV_OFF, CMD_FPV_OFF_NEG, PlutoDspC

        dsp = PlutoDspC()
        rng = np.random.default_rng(17)
        n = 20000
        t = np.arange(n, dtype=np.float64) / 20e6
        # Tone at +4.0 MHz (FPV carrier when LO = fc - 4.0 MHz) + white noise
        sig_pos4 = 0.25 * np.exp(+2j * np.pi * 4.0e6 * t) + 0.02 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
        iq_pos4 = np.empty(2 * n, dtype=np.int16)
        iq_pos4[0::2] = np.clip(np.round(sig_pos4.real * 2048.0), -32767, 32767).astype(np.int16)
        iq_pos4[1::2] = np.clip(np.round(sig_pos4.imag * 2048.0), -32767, 32767).astype(np.int16)

        cli_neg = json.loads(subprocess.check_output(
            [str(exe), "--test-raw", "-", "--mode", "fpv_off_neg", "--nfft", "512", "--nsamp", str(n)],
            input=iq_pos4.tobytes(),
        ))
        lib_neg = dsp.run(iq_pos4, CMD_FPV_OFF_NEG, nfft=512)
        lib_pos = dsp.run(iq_pos4, CMD_FPV_OFF, nfft=512)
        self.assertGreater(cli_neg["snr_db"], 10.0)
        self.assertAlmostEqual(cli_neg["snr_db"], lib_neg["snr_db"], delta=1e-3)
        self.assertAlmostEqual(cli_neg["band_db"], lib_neg["band_db"], delta=1e-3)
        self.assertAlmostEqual(cli_neg["noise_db"], lib_neg["noise_db"], delta=1e-3)
        # Same +4 MHz tone lies outside CMD_FPV_OFF [-8.5, +0.5] band -> SNR near 0 dB
        self.assertLess(abs(lib_pos["snr_db"]), 1.5)

        # Mirror check: tone at -6.0 MHz lies inside CMD_FPV_OFF_NEG noise band [-9.0, -3.5] -> SNR near 0 dB
        sig_neg6 = 0.25 * np.exp(-2j * np.pi * 6.0e6 * t) + 0.02 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
        iq_neg6 = np.empty(2 * n, dtype=np.int16)
        iq_neg6[0::2] = np.clip(np.round(sig_neg6.real * 2048.0), -32767, 32767).astype(np.int16)
        iq_neg6[1::2] = np.clip(np.round(sig_neg6.imag * 2048.0), -32767, 32767).astype(np.int16)
        lib_neg6 = dsp.run(iq_neg6, CMD_FPV_OFF_NEG, nfft=512)
        self.assertLess(abs(lib_neg6["snr_db"]), 1.5)


if __name__ == "__main__":
    unittest.main()
