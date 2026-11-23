#!/usr/bin/env python3
"""Receive-only HackRF power meter for one 2.4 GHz Wi-Fi channel.

This measures RF energy, not decoded Wi-Fi packets or a particular BSSID.
Higher (less negative) burst dBFS means stronger received energy with the
same antenna, frequency and gain settings. The Wi-Fi adapter can select the
target AP's current channel before the HackRF starts.
"""

from __future__ import annotations

import argparse
from collections import deque
import csv
from datetime import datetime, timezone
import math
from pathlib import Path
import shutil
import subprocess
import sys
import threading

import numpy as np

if __package__:
    from .wifi_meter_dashboard import start_dashboard
else:
    from wifi_meter_dashboard import start_dashboard


SAMPLE_RATE = 20_000_000
WINDOW_SAMPLES = 2_000  # 100 microseconds at 20 Msps
BLOCK_SAMPLES = 1_000_000  # 50 ms; keep RAM and display latency bounded
BLOCK_BYTES = BLOCK_SAMPLES * 2  # signed 8-bit I and Q
FULL_SCALE_POWER = 2 * 128.0**2
CSV_FIELDS_BASE = [
    "timestamp_utc", "angle_deg", "frequency_mhz", "lna_db", "vga_db",
    "burst_dbfs", "floor_dbfs", "clipped_percent",
]
CSV_FIELDS_HEAT = CSV_FIELDS_BASE + ["excess_db", "heat_0_to_100"]


def split_nmcli_row(line: str) -> list[str]:
    """Split nmcli terse output, where colons and backslashes are escaped."""
    fields: list[str] = []
    current: list[str] = []
    escaped = False
    for char in line:
        if escaped:
            current.append(char)
            escaped = False
        elif char == "\\":
            escaped = True
        elif char == ":":
            fields.append("".join(current))
            current = []
        else:
            current.append(char)
    if escaped:
        current.append("\\")
    fields.append("".join(current))
    return fields


def find_ap(ssid: str | None, bssid: str | None) -> tuple[float, str, str]:
    """Use an independent Wi-Fi adapter to find a known AP's center frequency."""
    if shutil.which("nmcli") is None:
        raise RuntimeError("nmcli is unavailable; use --freq-mhz for manual tuning")
    command = [
        "nmcli", "-t", "-e", "yes", "-f", "IN-USE,SSID,BSSID,FREQ,SIGNAL",
        "device", "wifi", "list", "--rescan", "auto",
    ]
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=25)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Wi-Fi scan timed out; use --freq-mhz if needed") from exc
    if result.returncode:
        detail = result.stderr.strip() or "unknown NetworkManager error"
        raise RuntimeError(f"Wi-Fi scan failed: {detail}; use --freq-mhz if needed")
    matches: list[tuple[float, str, str, bool]] = []
    for line in result.stdout.splitlines():
        fields = split_nmcli_row(line)
        if len(fields) != 5:
            continue
        in_use, name, address, frequency, _signal = fields
        try:
            center_mhz = float(frequency.split()[0])
        except (IndexError, ValueError):
            continue
        if not 2400 <= center_mhz <= 2500:
            continue  # The available Yagi is 2.4 GHz only.
        if ssid is not None and name != ssid:
            continue
        if bssid is not None and address.casefold() != bssid.casefold():
            continue
        if ssid is None and bssid is None and in_use.strip() != "*":
            continue
        matches.append((center_mhz, name, address, in_use.strip() == "*"))
    if not matches:
        target = f"SSID {ssid!r}" if ssid else (f"BSSID {bssid}" if bssid else "connected AP")
        raise RuntimeError(
            f"No 2.4 GHz {target} found. Check the Wi-Fi adapter or use --freq-mhz."
        )
    connected = [item for item in matches if item[3]]
    if len(connected) == 1:
        selected = connected[0]
    elif len(matches) == 1:
        selected = matches[0]
    else:
        choices = ", ".join(f"{name or '<hidden>'} {address} at {freq:g} MHz" for freq, name, address, _ in matches)
        raise RuntimeError(f"Multiple APs match ({choices}); select one with --bssid")
    return selected[:3]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--freq-mhz", type=float,
        help="manually set the 2.4 GHz center in MHz; skips Wi-Fi adapter lookup",
    )
    parser.add_argument(
        "--ssid", help="look up this 2.4 GHz AP with the Wi-Fi adapter instead of the connected AP",
    )
    parser.add_argument(
        "--bssid", help="select an exact AP MAC address when several APs share an SSID",
    )
    parser.add_argument(
        "--lna", type=int, default=24,
        help="HackRF IF gain in dB, 0..40 in steps of 8 (default: 24)",
    )
    parser.add_argument(
        "--vga", type=int, default=24,
        help="HackRF baseband gain in dB, 0..62 in steps of 2 (default: 24)",
    )
    parser.add_argument(
        "--interval", type=float, default=0.1,
        help="Display interval in seconds, at least 0.1 (default: 0.1)",
    )
    parser.add_argument(
        "--window-seconds", type=float, default=1.0,
        help="Rolling RF measurement window, 0.1..5 seconds (default: 1.0)",
    )
    parser.add_argument(
        "--cold-db", type=float, default=3.0,
        help="Minimum burst contrast before showing heat, mapped to 0 (default: 3 dB)",
    )
    parser.add_argument(
        "--hot-db", type=float, default=20.0,
        help="Excess above floor that maps to heat 100 (default: 20 dB)",
    )
    parser.add_argument(
        "--web", action="store_true",
        help="Serve a live heat plot on localhost",
    )
    parser.add_argument(
        "--port", type=int, default=8765,
        help="Local dashboard port with --web (default: 8765)",
    )
    parser.add_argument(
        "--seconds", type=float,
        help="Stop after this many seconds of samples; default: run until Ctrl-C",
    )
    parser.add_argument(
        "--angle-deg", type=float,
        help="Optional fixed antenna angle to label this run and its CSV rows",
    )
    parser.add_argument(
        "--csv", type=Path,
        help="Append each reading to a CSV file for comparing stationary angles",
    )
    args = parser.parse_args()
    if args.freq_mhz is not None:
        if args.ssid is not None or args.bssid is not None:
            parser.error("--freq-mhz cannot be combined with --ssid or --bssid")
        if not 2400 <= args.freq_mhz <= 2500:
            parser.error("--freq-mhz must be in the 2.4 GHz band (2400..2500)")
    if args.lna not in range(0, 41, 8):
        parser.error("--lna must be 0..40 in steps of 8")
    if args.vga not in range(0, 63, 2):
        parser.error("--vga must be 0..62 in steps of 2")
    if args.interval < 0.1:
        parser.error("--interval must be at least 0.1 second")
    if not 0.1 <= args.window_seconds <= 5:
        parser.error("--window-seconds must be between 0.1 and 5 seconds")
    if not args.hot_db > args.cold_db >= 0:
        parser.error("--hot-db must exceed --cold-db, and both must be nonnegative")
    if not 0 <= args.port <= 65535:
        parser.error("--port must be between 0 and 65535")
    if args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds must be positive")
    if shutil.which("hackrf_transfer") is None:
        parser.error("hackrf_transfer is not installed or is not on PATH")
    return args


def power_windows(data: bytes) -> tuple[np.ndarray, int, int]:
    """Return 100-us powers after removing receiver DC offset per block."""
    iq = np.frombuffer(data, dtype=np.int8).reshape(-1, 2)
    clipped = int(np.count_nonzero((iq == -128) | (iq == 127)))
    total_components = iq.size
    samples = iq.astype(np.float32)
    samples -= samples.mean(axis=0)
    sample_power = np.square(samples[:, 0]) + np.square(samples[:, 1])
    usable = (len(sample_power) // WINDOW_SAMPLES) * WINDOW_SAMPLES
    powers = sample_power[:usable].reshape(-1, WINDOW_SAMPLES).mean(axis=1)
    return powers / FULL_SCALE_POWER, clipped, total_components


def to_dbfs(power: float) -> float:
    return 10.0 * math.log10(max(power, 1e-12))


def heat_score(excess_db: float, cold_db: float, hot_db: float) -> float:
    return max(0.0, min(100.0, 100.0 * (excess_db - cold_db) / (hot_db - cold_db)))


def render(heat: float | None, excess: float, burst: float, floor: float,
           clip_percent: float, angle: float | None) -> str:
    marker = "  CLIPPING: reduce gain" if clip_percent > 0.1 else ""
    angle_text = f"  angle {angle:g}°" if angle is not None else ""
    if heat is None:
        return (
            f"NO CLEAR BURST --/100 [{' ' * 30}]"
            f"  +{excess:4.1f} dB  burst {burst:6.1f} dBFS"
            f"  floor {floor:6.1f} dBFS{angle_text}{marker}"
        )
    bars = max(0, min(30, round(heat * 30.0 / 100.0)))
    label = "COLD" if heat < 20 else "COOL" if heat < 50 else "WARM" if heat < 80 else "HOT "
    return (
        f"{label} {heat:3.0f}/100 [{('#' * bars):<30}]"
        f"  +{excess:4.1f} dB  burst {burst:6.1f} dBFS"
        f"  floor {floor:6.1f} dBFS{angle_text}{marker}"
    )


def drain_stderr(pipe, lines: list[str]) -> None:
    for raw in pipe:
        lines.append(raw.decode("utf-8", errors="replace").rstrip())
        if len(lines) > 30:
            del lines[:-30]


def check_csv_settings(path: Path, frequency_mhz: float, lna: int, vga: int) -> bool:
    """Validate a log and return whether it has the new heat columns."""
    if not path.exists() or path.stat().st_size == 0:
        return True
    with path.open(newline="", encoding="utf-8") as source:
        reader = csv.DictReader(source)
        if reader.fieldnames not in (CSV_FIELDS_BASE, CSV_FIELDS_HEAT):
            raise ValueError("CSV header is not a meter log")
        for row in reader:
            try:
                same_settings = (
                    float(row["frequency_mhz"]) == frequency_mhz
                    and int(row["lna_db"]) == lna
                    and int(row["vga_db"]) == vga
                )
            except (TypeError, ValueError) as exc:
                raise ValueError("CSV contains an invalid settings row") from exc
            if not same_settings:
                raise ValueError(
                    "CSV contains another frequency or gain; use a new file "
                    "and repeat the angular scan"
                )
        return reader.fieldnames == CSV_FIELDS_HEAT


def main() -> int:
    args = parse_args()
    if args.freq_mhz is None:
        try:
            freq_mhz, ssid, bssid = find_ap(args.ssid, args.bssid)
        except RuntimeError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 2
        print(f"Wi-Fi adapter found {ssid or '<hidden>'} ({bssid}) at {freq_mhz:g} MHz.")
    else:
        freq_mhz = args.freq_mhz
    csv_has_heat = True
    if args.csv:
        try:
            csv_has_heat = check_csv_settings(args.csv, freq_mhz, args.lna, args.vga)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 2
    freq_hz = round(freq_mhz * 1_000_000)
    command = [
        "hackrf_transfer", "-r", "-", "-f", str(freq_hz),
        "-s", str(SAMPLE_RATE), "-b", str(SAMPLE_RATE),
        "-l", str(args.lna), "-g", str(args.vga),
        "-a", "0", "-p", "0",
    ]
    print(
        f"Receive only: {freq_mhz:g} MHz, 20 Msps, LNA {args.lna} dB, "
        f"VGA {args.vga} dB, RF amp off. Higher burst dBFS = stronger.",
        flush=True,
    )
    print(
        f"Heat 0={args.cold_db:g} dB and 100={args.hot_db:g} dB above floor; "
        f"updates every {args.interval:g} s from a {args.window_seconds:g} s rolling window.",
        flush=True,
    )
    print("Power includes every transmitter on this channel. Press Ctrl-C to stop.", flush=True)

    csv_file = None
    writer = None
    process = None
    stderr_lines: list[str] = []
    burst_history: list[float] = []
    detected_bursts: list[float] = []
    stream_ended_early = False
    dashboard = None
    dashboard_store = None
    try:
        if args.web:
            try:
                dashboard, dashboard_store = start_dashboard(args.port, freq_mhz)
            except OSError as exc:
                print(f"Error starting dashboard: {exc}", file=sys.stderr)
                return 2
            print(f"Live plot: http://127.0.0.1:{dashboard.server_port}/", flush=True)
        if args.csv:
            exists = args.csv.exists() and args.csv.stat().st_size > 0
            csv_file = args.csv.open("a", newline="", encoding="utf-8")
            writer = csv.writer(csv_file)
            if not exists:
                writer.writerow(CSV_FIELDS_HEAT)
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        assert process.stdout is not None and process.stderr is not None
        thread = threading.Thread(
            target=drain_stderr, args=(process.stderr, stderr_lines), daemon=True
        )
        thread.start()
        interval_blocks = max(1, round(args.interval * SAMPLE_RATE / BLOCK_SAMPLES))
        rolling_blocks = max(1, round(args.window_seconds * SAMPLE_RATE / BLOCK_SAMPLES))
        max_blocks = (
            math.ceil(args.seconds * SAMPLE_RATE / BLOCK_SAMPLES)
            if args.seconds is not None else None
        )
        block_count = 0
        windows: deque[np.ndarray] = deque(maxlen=rolling_blocks)
        clip_counts: deque[tuple[int, int]] = deque(maxlen=rolling_blocks)
        while max_blocks is None or block_count < max_blocks:
            raw = process.stdout.read(BLOCK_BYTES)
            if len(raw) != BLOCK_BYTES:
                stream_ended_early = True
                print("HackRF sample stream ended early.", file=sys.stderr)
                break
            powers, block_clipped, block_components = power_windows(raw)
            windows.append(powers)
            clip_counts.append((block_clipped, block_components))
            block_count += 1
            if block_count % interval_blocks and (
                max_blocks is None or block_count != max_blocks
            ):
                continue
            values = np.concatenate(windows)
            # A quiet AP may transmit for only a few 100-us windows.
            burst = to_dbfs(float(np.percentile(values, 99.9)))
            floor = to_dbfs(float(np.median(values)))
            clipped = sum(item[0] for item in clip_counts)
            total_components = sum(item[1] for item in clip_counts)
            clip_percent = 100.0 * clipped / total_components
            excess = burst - floor
            heat = (
                heat_score(excess, args.cold_db, args.hot_db)
                if excess >= args.cold_db else None
            )
            burst_history.append(burst)
            if heat is not None:
                detected_bursts.append(burst)
            line = render(heat, excess, burst, floor, clip_percent, args.angle_deg)
            if sys.stdout.isatty():
                print("\r" + line.ljust(130), end="", flush=True)
            else:
                print(line, flush=True)
            if dashboard_store is not None:
                dashboard_store.add(heat, excess, burst, floor, clip_percent)
            if writer:
                row = [
                    datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                    "" if args.angle_deg is None else args.angle_deg,
                    freq_mhz, args.lna, args.vga,
                    f"{burst:.2f}", f"{floor:.2f}", f"{clip_percent:.4f}",
                ]
                if csv_has_heat:
                    row.extend([f"{excess:.2f}", "" if heat is None else f"{heat:.1f}"])
                writer.writerow(row)
                csv_file.flush()
    except KeyboardInterrupt:
        pass
    finally:
        if sys.stdout.isatty():
            print()
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            if stream_ended_early or not burst_history:
                if not burst_history:
                    print("HackRF produced no complete readings.", file=sys.stderr)
                if stderr_lines:
                    print("\n".join(stderr_lines[-8:]), file=sys.stderr)
        if csv_file is not None:
            csv_file.close()
        if dashboard is not None:
            dashboard.shutdown()
            dashboard.server_close()
    if detected_bursts:
        print(f"Median detected burst for this run: {float(np.median(detected_bursts)):.1f} dBFS")
    elif burst_history:
        print("No channel burst resolved during this run; idle air or signal too weak.")
    return 0 if burst_history and not stream_ended_early else 1


if __name__ == "__main__":
    raise SystemExit(main())
