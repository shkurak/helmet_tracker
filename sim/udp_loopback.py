"""Localhost UDP loopback chaos harness for real `src/pluto_snr/client.py` (`PlutoSnrClient` + `PlutoSnrScanRx`).

Runs a local UDP server on `127.0.0.1:0` speaking the EXACT binary wire protocol of
`src/pluto_snr/pluto_snr.c` / `src/pluto_snr/client.py`:
  - Request  (28 B, `<IIBBHQiI`): magic, seq, cmd, ant_id, nfft, freq_hz, gain_db, n_samples
  - Reply    (48 B, `<IIBBhffffIIfff`): header + DSP telemetry
  - CMD_SPEC (336 B): 48 B header + 72 float32 linear mean PSD bins over [-9, +9] MHz
  - `CMD_FLAG_DMA_ACK` (0x80) -> immediate `CMD_DMA_DONE` (5) ACK + asynchronous DSP reply

Backed directly by `VirtualPlutoSnrRx` + `PlutoDspC`, with a `VirtualRfSwitch` verifying
strict `select_fn(next_ant)` ordering AFTER `CMD_DMA_DONE`, plus fault/chaos injection:
  - `drop_prob`: dropped UDP replies & DMA ACKs
  - `reorder_prob`: final DSP reply sent before `CMD_DMA_DONE` / out-of-order seq replies
  - `stale_pkt_prob`: stale old-seq packet injection (verifying `_drain_stale()` & seq filtering)
  - `disconnect_window`: Pluto USB/Ethernet dropout -> `TimeoutError` -> clean reconnect recovery
"""
from __future__ import annotations

import collections
import heapq
import socket
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from pluto_snr import client as psc
from sim.virtual_rx import VirtualPlutoSnrRx


@dataclass
class ChaosConfig:
    """UDP fault & timing chaos configuration for `UdpLoopbackServer`."""
    dsp_delay_s: float = 0.003           # simulated Core 1 async DSP latency after DMA_DONE
    dma_delay_s: float = 0.0003          # simulated Core 0 DMA refill latency
    drop_prob: float = 0.0               # probability of dropping final reply (and 0.5x for DMA_DONE)
    reorder_prob: float = 0.0            # probability of sending final DSP reply BEFORE CMD_DMA_DONE / out of seq
    stale_pkt_prob: float = 0.0          # probability of injecting stale old-seq packets
    disconnect_window: tuple[float, float] | None = None  # (t_start_s, t_end_s) wall time from server start
    seed: int = 505


class VirtualRfSwitch:
    """Tracks Pi GPIO antenna selection calls and detects any unsafe mid-DMA switch violation."""

    def __init__(self, initial_ant: str = "az0"):
        self._lock = threading.Lock()
        self.current_ant = str(initial_ant)
        self.server: UdpLoopbackServer | None = None
        self.trace: list[tuple[float, str, int, bool]] = []   # (t_mono, ant, dma_done_count, violated_dma)
        self.violations: int = 0

    def select(self, name: str):
        with self._lock:
            t_now = time.monotonic()
            dma_cnt = self.server.dma_done_count if self.server is not None else 0
            dma_busy = self.server.dma_active if self.server is not None else False
            if dma_busy:
                self.violations += 1
            self.current_ant = str(name)
            self.trace.append((t_now, str(name), int(dma_cnt), bool(dma_busy)))

    def close(self):
        pass


class UdpLoopbackServer:
    """Real binary-protocol `pluto_snr` UDP daemon running on `127.0.0.1:0` over `VirtualPlutoSnrRx`."""

    def __init__(
        self,
        rx: VirtualPlutoSnrRx,
        switch: VirtualRfSwitch | None = None,
        chaos: ChaosConfig | None = None,
    ):
        self.rx = rx
        self.switch = switch or VirtualRfSwitch(rx.array.port_order[0])
        self.switch.server = self
        self.chaos = chaos or ChaosConfig()
        self._rng = np.random.default_rng(self.chaos.seed)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.02)
        self.host, self.port = self.sock.getsockname()

        self._t0 = time.monotonic()
        self._stop_ev = threading.Event()
        self._rx_lock = threading.Lock()
        self._sock_lock = threading.Lock()
        self._closed = False

        self._send_cv = threading.Condition()
        self._send_q: list[tuple[float, int, tuple[str, int], bytes]] = []
        self._send_id = 0

        self._manual_disconnect = False
        self.fc_hz = 5806_000_000
        self.gain = int(rx.gain)
        self.dma_active = False
        self.dma_done_count = 0
        self.events: list[tuple[str, int, str, float]] = []
        self._recent_pkts: collections.deque[bytes] = collections.deque(maxlen=32)

        self.stats: dict[str, int] = dict(
            requests=0,
            pings=0,
            set_only=0,
            captures=0,
            dma_acks_sent=0,
            replies_sent=0,
            dropped_dma_acks=0,
            dropped_replies=0,
            dropped_disconnect=0,
            reordered=0,
            stale_injected=0,
        )

        self._send_th = threading.Thread(target=self._sender_loop, daemon=True)
        self._recv_th = threading.Thread(target=self._recv_loop, daemon=True)
        self._send_th.start()
        self._recv_th.start()

    def __enter__(self) -> "UdpLoopbackServer":
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def set_disconnected(self, disconnected: bool):
        """Force simulated Pluto USB/Ethernet dropout on or off immediately."""
        self._manual_disconnect = bool(disconnected)

    def _is_disconnected(self) -> bool:
        if self._manual_disconnect:
            return True
        win = self.chaos.disconnect_window
        if win is not None:
            dt = time.monotonic() - self._t0
            return win[0] <= dt <= win[1]
        return False

    def _schedule_send(self, peer: tuple[str, int], payload: bytes, delay_s: float = 0.0):
        due = time.monotonic() + max(0.0, float(delay_s))
        with self._send_cv:
            self._send_id += 1
            heapq.heappush(self._send_q, (due, self._send_id, peer, payload))
            self._send_cv.notify()

    def _sender_loop(self):
        while not self._stop_ev.is_set():
            with self._send_cv:
                while not self._send_q and not self._stop_ev.is_set():
                    self._send_cv.wait(timeout=0.05)
                if self._stop_ev.is_set():
                    return
                due = self._send_q[0][0]
                rem = due - time.monotonic()
                if rem > 0.0:
                    self._send_cv.wait(timeout=min(rem, 0.05))
                    continue
                _, _, peer, payload = heapq.heappop(self._send_q)
            with self._sock_lock:
                if not self._closed:
                    try:
                        self.sock.sendto(payload, peer)
                    except OSError:
                        pass

    def _maybe_inject_stale(self, peer: tuple[str, int]):
        if self.chaos.stale_pkt_prob <= 0.0 or not self._recent_pkts:
            return
        if float(self._rng.random()) < self.chaos.stale_pkt_prob:
            idx = int(self._rng.integers(0, len(self._recent_pkts)))
            stale_pkt = self._recent_pkts[idx]
            self.stats["stale_injected"] += 1
            # Inject immediately (mid-transaction) or slightly delayed (sits for next _drain_stale)
            delay = 0.0 if float(self._rng.random()) < 0.6 else 0.002
            self._schedule_send(peer, stale_pkt, delay_s=delay)

    def _slot_dur_for_cmd(self, base_cmd: int) -> float:
        if base_cmd in (psc.CMD_FPV, psc.CMD_FPV_OFF, psc.CMD_FPV_OFF_NEG):
            return 0.0031
        if base_cmd == psc.CMD_MAVIC:
            return 0.0305
        return 0.035

    def _recv_loop(self):
        while not self._stop_ev.is_set():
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
            self.stats["requests"] += 1

            if self._is_disconnected():
                self.stats["dropped_disconnect"] += 1
                continue

            base_cmd = cmd & 0x7F
            want_ack = bool(cmd & psc.CMD_FLAG_DMA_ACK)
            if freq_hz > 0:
                self.fc_hz = int(freq_hz)
            if gain_db >= 0:
                self.gain = int(gain_db)
                with self._rx_lock:
                    self.rx.set_gain(self.gain)

            self._maybe_inject_stale(peer)

            if base_cmd in (psc.CMD_PING, psc.CMD_SET_ONLY):
                if base_cmd == psc.CMD_PING:
                    self.stats["pings"] += 1
                else:
                    self.stats["set_only"] += 1
                if self.chaos.drop_prob > 0.0 and float(self._rng.random()) < self.chaos.drop_prob:
                    self.stats["dropped_replies"] += 1
                    continue
                rep = psc.REP_STRUCT.pack(
                    psc.PSNR_MAGIC, seq, base_cmd, ant_id, 0,
                    0.0, 0.0, 0.0, 0.0, 0, 0, 0.0, 0.0, 0.0,
                )
                self._recent_pkts.append(rep)
                self.stats["replies_sent"] += 1
                self._schedule_send(peer, rep, delay_s=0.0)
                continue

            # Capture + DSP path (CMD_FPV, CMD_FPV_OFF, CMD_FPV_OFF_NEG, CMD_MAVIC, CMD_SPEC)
            port_name = self.switch.current_ant
            self.dma_active = True
            self.events.append(("dma_start", seq, port_name, time.monotonic()))
            if self.chaos.dma_delay_s > 0.0:
                time.sleep(self.chaos.dma_delay_s)

            tune_fc_mhz = self.fc_hz / 1e6
            ns = int(n_samp) if n_samp > 0 else (20000 if base_cmd in (psc.CMD_FPV, psc.CMD_FPV_OFF, psc.CMD_FPV_OFF_NEG) else self.rx.n_sweep)
            nfft_eff = int(nfft) if nfft > 0 else 512
            with self._rx_lock:
                rep_d = self.rx._capture_slot(
                    port_name, tune_fc_mhz, ns, base_cmd, nfft_eff,
                    slot_dur_s=self._slot_dur_for_cmd(base_cmd), imu_fn=None,
                )

            self.dma_active = False
            self.dma_done_count += 1
            self.stats["captures"] += 1
            self.events.append(("dma_done", seq, port_name, time.monotonic()))

            ack_pkt = psc.REP_STRUCT.pack(
                psc.PSNR_MAGIC, seq, psc.CMD_DMA_DONE, ant_id, 0,
                0.0, 0.0, 0.0, 0.0, int(rep_d.get("cap_us", 1000)), 0, 0.0, 0.0, 0.0,
            )
            hdr = psc.REP_STRUCT.pack(
                psc.PSNR_MAGIC, seq, base_cmd, ant_id, 0,
                float(rep_d["band_db"]),
                float(rep_d["noise_db"]),
                float(rep_d["snr_db"]),
                float(rep_d["peak"]),
                int(rep_d.get("cap_us", 1000)),
                int(rep_d.get("dsp_us", 1500)),
                float(rep_d.get("contrast", 0.0)),
                float(rep_d.get("cfo_hz", 0.0)),
                float(rep_d.get("cp_p1", 0.0)),
            )
            if base_cmd == psc.CMD_SPEC:
                spec72 = rep_d["spec"]
                rep_pkt = hdr + psc.SPEC_STRUCT.pack(*[float(v) for v in spec72])
            else:
                rep_pkt = hdr

            drop_ack = want_ack and (self.chaos.drop_prob > 0.0) and (float(self._rng.random()) < 0.5 * self.chaos.drop_prob)
            drop_rep = (self.chaos.drop_prob > 0.0) and (float(self._rng.random()) < self.chaos.drop_prob)
            reorder = (self.chaos.reorder_prob > 0.0) and (float(self._rng.random()) < self.chaos.reorder_prob)

            if reorder:
                self.stats["reordered"] += 1

            # Normal order: immediate DMA_DONE, delayed DSP reply.
            # Reordered: final DSP reply arrives BEFORE DMA_DONE (or with randomized overlap jitter)!
            if reorder and want_ack:
                ack_delay = max(0.002, self.chaos.dsp_delay_s + 0.003)
                rep_delay = 0.0
            else:
                ack_delay = 0.0
                rep_delay = self.chaos.dsp_delay_s
                if reorder:
                    rep_delay = float(self._rng.uniform(0.0, max(0.001, 2.5 * self.chaos.dsp_delay_s)))

            if want_ack:
                if drop_ack:
                    self.stats["dropped_dma_acks"] += 1
                else:
                    self.stats["dma_acks_sent"] += 1
                    self._schedule_send(peer, ack_pkt, delay_s=ack_delay)

            if drop_rep:
                self.stats["dropped_replies"] += 1
            else:
                self._recent_pkts.append(rep_pkt)
                self.stats["replies_sent"] += 1
                self._schedule_send(peer, rep_pkt, delay_s=rep_delay)

    def make_client_and_scan_rx(
        self,
        timeout: float = 0.5,
        sweep_ants: tuple[str, ...] | None = None,
        pipelined: bool = True,
    ) -> tuple[psc.PlutoSnrClient, psc.PlutoSnrScanRx]:
        """Create a real `PlutoSnrClient` + `PlutoSnrScanRx` pointed at this loopback server."""
        cli = psc.PlutoSnrClient(self.host, self.port, timeout=timeout)
        sw_ants = sweep_ants if sweep_ants is not None else self.rx.sweep_ants
        srx = psc.PlutoSnrScanRx(
            cli,
            ants=self.switch,
            n_sweep=self.rx.n_sweep,
            nfft_sweep=self.rx.nfft_sweep,
            sweep_ants=sw_ants,
            pipelined=pipelined,
            gain=self.rx.gain,
        )
        return cli, srx

    def verify_switch_safety(self) -> tuple[bool, str]:
        """Verify zero mid-DMA antenna switch violations across the entire session."""
        if self.switch.violations > 0:
            return False, f"{self.switch.violations} mid-DMA GPIO switch violation(s)"
        # Verify monotonic non-decreasing DMA count across all switch calls
        prev_dma = -1
        for _, ant, dma_cnt, violated in self.switch.trace:
            if violated or dma_cnt < prev_dma:
                return False, f"unsafe switch to {ant} at dma_cnt={dma_cnt} (prev={prev_dma})"
            prev_dma = dma_cnt
        return True, f"OK ({len(self.switch.trace)} switches, {self.dma_done_count} DMAs, 0 mid-DMA violations)"

    def close(self):
        self._stop_ev.set()
        with self._send_cv:
            self._send_cv.notify_all()
        self._recv_th.join(timeout=1.0)
        self._send_th.join(timeout=1.0)
        with self._sock_lock:
            if not self._closed:
                self._closed = True
                self.sock.close()
