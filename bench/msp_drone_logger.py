#!/usr/bin/env python3
"""Betaflight MSP telemetry logger for UART3 / USB (zero SPI2 SD card load).

Polls standard Betaflight MSP (API 1.47) over UART3 (115200 baud) or USB VCP:
  10 Hz: MSP_RAW_GPS (106), MSP_ATTITUDE (108), MSP_ALTITUDE (109), MSP_RAW_IMU (102)
   5 Hz: MSP_RC (105)
   1 Hz: MSP_VTX_CONFIG (88), MSP_ANALOG (110), MSP_STATUS_EX (150),
         MSP_COMP_GPS (107), MSP_DEBUG (254)
 0.2 Hz: MSP_RTC (246)

Writes one JSONL record per 10 Hz cycle. Pure Python stdlib (no pyserial needed).
Never sends EEPROM_WRITE.
"""
import argparse
import glob
import json
import math
import os
import select
import struct
import sys
import termios
import time
from datetime import datetime, timezone


# MSP v1 command IDs
MSP_RAW_IMU = 102
MSP_RC = 105
MSP_RAW_GPS = 106
MSP_COMP_GPS = 107
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_VTX_CONFIG = 88
MSP_STATUS_EX = 150
MSP_RTC = 246
MSP_DEBUG = 254

# RAM-only OSD write commands (never saved to EEPROM)
MSP_SET_NAME = 11
MSP_SET_OSD_CONFIG = 85
MSP2_SET_TEXT = 0x3007


def msp_v1_frame(cmd: int, payload: bytes = b"") -> bytes:
    ck = len(payload) ^ cmd
    for b in payload:
        ck ^= b
    return b"$M<" + bytes([len(payload), cmd]) + payload + bytes([ck & 0xFF])


def msp_v2_frame(cmd: int, payload: bytes = b"") -> bytes:
    body = bytes([0]) + cmd.to_bytes(2, "little") + len(payload).to_bytes(2, "little") + payload
    crc = 0
    for b in body:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return b"$X<" + body + bytes([crc])


def open_serial(port: str, baud: int = 115200) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    bconst = getattr(termios, f"B{baud}")
    attrs[4] = bconst
    attrs[5] = bconst
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def auto_port() -> str:
    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*", "/dev/serial0"):
        for p in sorted(glob.glob(pattern)):
            try:
                fd = os.open(p, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                os.close(fd)
                return p
            except OSError:
                pass
    raise FileNotFoundError("No accessible serial port found (/dev/ttyACM*, /dev/ttyUSB*, /dev/serial0)")


class MspParser:
    """Incremental parser for mixed MSPv1 ($M> / $M!) and MSPv2 ($X> / $X!) replies."""

    def __init__(self):
        self.buf = bytearray()
        self.errors = 0

    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self.buf.extend(data)
        frames = []
        while len(self.buf) >= 3:
            if self.buf[0] != 0x24:  # '$'
                idx = self.buf.find(b"$", 1)
                if idx < 0:
                    self.buf.clear()
                    break
                del self.buf[:idx]
                continue
            ver = self.buf[1]
            kind = self.buf[2]
            if ver == 0x4D and kind in (0x3E, 0x21):  # $M> or $M!
                if len(self.buf) < 6:
                    break
                size = self.buf[3]
                cmd = self.buf[4]
                if len(self.buf) < 6 + size:
                    break
                payload = bytes(self.buf[5 : 5 + size])
                ck = self.buf[5 + size]
                calc = size ^ cmd
                for b in payload:
                    calc ^= b
                del self.buf[: 6 + size]
                if (calc & 0xFF) == ck:
                    if kind == 0x21:
                        self.errors += 1
                    else:
                        frames.append((cmd, payload))
            elif ver == 0x58 and kind in (0x3E, 0x21):  # $X> or $X!
                if len(self.buf) < 9:
                    break
                cmd = int.from_bytes(self.buf[4:6], "little")
                size = int.from_bytes(self.buf[6:8], "little")
                if len(self.buf) < 9 + size:
                    break
                body = bytes(self.buf[3 : 8 + size])
                ck = self.buf[8 + size]
                crc = 0
                for b in body:
                    crc ^= b
                    for _ in range(8):
                        crc = ((crc << 1) ^ 0xD5) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
                payload = bytes(self.buf[8 : 8 + size])
                del self.buf[: 9 + size]
                if crc == ck:
                    if kind == 0x21:
                        self.errors += 1
                    else:
                        frames.append((cmd, payload))
            else:
                del self.buf[:1]
        return frames


def decode_frame(cmd: int, d: bytes):
    if cmd == MSP_RAW_GPS and len(d) >= 16:
        fix, sats, lat, lon, alt_m, spd_cms, cog_ddeg = struct.unpack("<BBiihHH", d[:16])
        hdop = struct.unpack("<H", d[16:18])[0] / 100.0 if len(d) >= 18 else None
        return "gps", {
            "fix": fix,
            "sats": sats,
            "lat": round(lat * 1e-7, 7),
            "lon": round(lon * 1e-7, 7),
            "alt_m": alt_m,
            "spd_ms": round(spd_cms * 0.01, 2),
            "cog_deg": round(cog_ddeg * 0.1, 1),
            "hdop": hdop,
        }
    if cmd == MSP_COMP_GPS and len(d) >= 5:
        dist_m, dir_deg, upd = struct.unpack("<HHB", d[:5])
        return "comp_gps", {"home_dist_m": dist_m, "home_dir_deg": dir_deg, "upd": upd}
    if cmd == MSP_ATTITUDE and len(d) >= 6:
        roll, pitch, yaw = struct.unpack("<hhh", d[:6])
        return "att", {"roll": round(roll * 0.1, 1), "pitch": round(pitch * 0.1, 1), "yaw": yaw}
    if cmd == MSP_ALTITUDE and len(d) >= 6:
        est_cm, vario_cms = struct.unpack("<ih", d[:6])
        return "alt", {"est_m": round(est_cm * 0.01, 2), "vario_ms": round(vario_cms * 0.01, 2)}
    if cmd == MSP_RAW_IMU and len(d) >= 18:
        ax, ay, az, gx, gy, gz, mx, my, mz = struct.unpack("<9h", d[:18])
        return "imu", {"acc": [ax, ay, az], "gyro": [gx, gy, gz], "mag": [mx, my, mz]}
    if cmd == MSP_RC and len(d) >= 8:
        n = min(16, len(d) // 2)
        return "rc", list(struct.unpack(f"<{n}H", d[: 2 * n]))
    if cmd == MSP_VTX_CONFIG and len(d) >= 8:
        vtype, band, ch, pwr, pit, freq, ready, lp_disarm = struct.unpack("<BBBBBHBb", d[:9]) if len(d) >= 9 else (
            *struct.unpack("<BBBBBH", d[:7]), d[7], 0
        )
        return "vtx", {
            "type": vtype,
            "band": band,
            "ch": ch,
            "power": pwr,
            "pit": pit,
            "freq_mhz": freq,
            "ready": ready,
        }
    if cmd == MSP_ANALOG and len(d) >= 7:
        vbat_d10, mah, rssi, amp_c = struct.unpack("<BHHh", d[:7])
        vbat = struct.unpack("<H", d[7:9])[0] * 0.01 if len(d) >= 9 else vbat_d10 * 0.1
        return "analog", {"vbat": round(vbat, 2), "amp": round(amp_c * 0.01, 2), "mah": mah}
    if cmd == MSP_STATUS_EX and len(d) >= 13:
        cyc, i2c_err, sensors, mode_flags, profile, cpuload = struct.unpack("<HHHIBH", d[:13])
        return "status", {
            "armed": bool(mode_flags & 1),
            "cpu": cpuload,
            "cycle_us": cyc,
            "profile": profile,
        }
    if cmd == MSP_RTC and len(d) >= 9:
        yr, mo, dy, hr, mn, sc, ms = struct.unpack("<HBBBBBH", d[:9])
        return "rtc", f"{yr:04d}-{mo:02d}-{dy:02d}T{hr:02d}:{mn:02d}:{sc:02d}.{ms:03d}Z"
    if cmd == MSP_DEBUG and len(d) >= 8:
        n = min(8, len(d) // 2)
        return "debug", list(struct.unpack(f"<{n}h", d[: 2 * n]))
    return None, None


def unique_out_path(path: str) -> str:
    if not os.path.exists(path):
        return path
    root, ext = os.path.splitext(path)
    i = 2
    while os.path.exists(f"{root}_{i}{ext}"):
        i += 1
    return f"{root}_{i}{ext}"


def main():
    ap = argparse.ArgumentParser(description="Betaflight MSP UART3/USB telemetry logger")
    ap.add_argument("--port", default=None, help="Serial device (default: auto-detect)")
    ap.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    ap.add_argument("--secs", type=float, default=0.0, help="Stop after N seconds (0 = run until Ctrl-C)")
    ap.add_argument("--out", default=None, help="Output JSONL file (default: logs/drone_msp_<ts>.jsonl)")
    ap.add_argument("--osd-hz", type=float, default=0.0, help="Optional RAM-only OSD stress test rate (Hz)")
    args = ap.parse_args()

    port = args.port or auto_port()
    out_path = args.out
    if out_path is None:
        os.makedirs("logs", exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M")
        out_path = unique_out_path(f"logs/drone_msp_{stamp}.jsonl")
    else:
        parent = os.path.dirname(out_path)
        if parent:
            os.makedirs(parent, exist_ok=True)

    fast_cmds = (MSP_RAW_GPS, MSP_ATTITUDE, MSP_ALTITUDE, MSP_RAW_IMU)
    rc_cmds = (MSP_RC,)
    slow_cmds = (MSP_VTX_CONFIG, MSP_ANALOG, MSP_STATUS_EX, MSP_COMP_GPS, MSP_DEBUG)
    rtc_cmds = (MSP_RTC,)

    fast_pkt = b"".join(msp_v1_frame(c) for c in fast_cmds)
    rc_pkt = b"".join(msp_v1_frame(c) for c in rc_cmds)
    slow_pkt = b"".join(msp_v1_frame(c) for c in slow_cmds)
    rtc_pkt = b"".join(msp_v1_frame(c) for c in rtc_cmds)

    fd = open_serial(port, args.baud)
    parser = MspParser()
    state: dict = {}
    rx_counts: dict[int, int] = {}
    t0 = time.monotonic()
    next_10hz = t0
    next_5hz = t0
    next_1hz = t0
    next_rtc = t0
    next_osd = t0
    next_print = t0 + 1.0
    osd_ticks = 0
    rows = 0

    print(f"Logging MSP from {port} @ {args.baud} -> {out_path} (osd_hz={args.osd_hz})")
    try:
        with open(out_path, "w", buffering=1) as fp:
            while True:
                now = time.monotonic()
                dt = now - t0
                if args.secs > 0 and dt >= args.secs:
                    break

                tx = bytearray()
                log_now = False
                if now >= next_10hz:
                    tx.extend(fast_pkt)
                    next_10hz += 0.1
                    if next_10hz < now:
                        next_10hz = now + 0.1
                    log_now = True
                if now >= next_5hz:
                    tx.extend(rc_pkt)
                    next_5hz += 0.2
                    if next_5hz < now:
                        next_5hz = now + 0.2
                if now >= next_1hz:
                    tx.extend(slow_pkt)
                    next_1hz += 1.0
                    if next_1hz < now:
                        next_1hz = now + 1.0
                if now >= next_rtc:
                    tx.extend(rtc_pkt)
                    next_rtc += 5.0
                if args.osd_hz > 0 and now >= next_osd:
                    col = max(0, min(27, int(round(13.5 + 13.0 * math.sin(2.0 * math.pi * 0.25 * dt)))))
                    row = max(2, min(12, int(round(7.0 + 4.5 * math.cos(2.0 * math.pi * 0.17 * dt)))))
                    pos = 0x3800 | (row << 5) | col
                    craft = f"C{osd_ticks % 10000:04d} X{col:02d} Y{row:02d}".encode("ascii")
                    pilot = f"P{osd_ticks % 10000:04d} {args.osd_hz:2.0f}HZ".encode("ascii")
                    tx.extend(msp_v1_frame(MSP_SET_OSD_CONFIG, bytes([2, pos & 0xFF, pos >> 8])))
                    tx.extend(msp_v1_frame(MSP_SET_NAME, craft))
                    tx.extend(msp_v2_frame(MSP2_SET_TEXT, bytes([1, len(pilot)]) + pilot))
                    osd_ticks += 1
                    next_osd += 1.0 / args.osd_hz
                    if next_osd < now:
                        next_osd = now + 1.0 / args.osd_hz

                if tx:
                    os.write(fd, tx)

                # Drain replies cleanly (short wait up to 15 ms)
                wait_end = min(next_10hz, next_osd if args.osd_hz > 0 else next_10hz)
                timeout = max(0.002, min(0.015, wait_end - time.monotonic()))
                r, _, _ = select.select([fd], [], [], timeout)
                if r:
                    try:
                        chunk = os.read(fd, 4096)
                        for cmd, payload in parser.feed(chunk):
                            rx_counts[cmd] = rx_counts.get(cmd, 0) + 1
                            k, v = decode_frame(cmd, payload)
                            if k is not None:
                                state[k] = v
                    except BlockingIOError:
                        pass

                if log_now and state:
                    rec = {"t_s": round(dt, 3), "ts": round(time.time(), 3)}
                    rec.update(state)
                    fp.write(json.dumps(rec, separators=(",", ":")) + "\n")
                    rows += 1

                if now >= next_print:
                    gps = state.get("gps", {})
                    att = state.get("att", {})
                    imu = state.get("imu", {})
                    vtx = state.get("vtx", {})
                    st = state.get("status", {})
                    an = state.get("analog", {})
                    print(
                        f"t={dt:5.1f}s rows={rows:4d} gps={gps.get('sats', '?')}sat/fix{gps.get('fix', '?')} "
                        f"alt={gps.get('alt_m', '?')}m att=({att.get('roll', '?')},{att.get('pitch', '?')},{att.get('yaw', '?')}) "
                        f"az={imu.get('acc', [0, 0, 0])[2]} vtx={vtx.get('freq_mhz', '?')}MHz/p{vtx.get('power', '?')} "
                        f"vbat={an.get('vbat', '?')}V cpu={st.get('cpu', '?')}% err={parser.errors}"
                    )
                    next_print += 1.0
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)
        dur = max(1e-3, time.monotonic() - t0)
        summary = {c: f"{n} ({n / dur:.1f}Hz)" for c, n in sorted(rx_counts.items())}
        print(f"\nDone: {rows} rows in {dur:.1f}s ({rows / dur:.1f} Hz), msp_err={parser.errors}")
        print(f"RX counts by MSP ID: {summary}")


if __name__ == "__main__":
    main()
