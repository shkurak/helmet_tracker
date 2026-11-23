#!/usr/bin/env python3
"""Live bearing page: df_live.py's meter loop with a browser view (default http://localhost:8800).

Same options as df_live.py, plus --port / --host / --no-browser. The terminal still prints every update and the log
is written as before; the page gets each update over Server-Sent Events and draws the dial, both antenna levels, the
history and (with --freqs) dDB per frequency. Self-contained, no internet needed in the field. --host 0.0.0.0 makes it
reachable from another device on the same network.

  python3 src/df_web.py --fc 5819.0 --freqs 5750:5870:40 --tone 0.4 --ms 10 --gain 50 \\
      --cal cal/df_pattern_20261023_2115_mirrored.json
"""
import json
import math
import queue
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import df_live as d

PAGE = Path(__file__).with_name("df_web.html")


def clean(x):
    """NaN and inf are not valid JSON: send them as null."""
    if isinstance(x, float) and not math.isfinite(x):
        return None
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    return x


class Hub:
    """Fans every message out to the connected pages; a new page first gets the config and the recent history."""

    def __init__(self):
        self.lock = threading.Lock()
        self.clients = set()
        self.config = b""
        self.recent = []

    @staticmethod
    def msg(kind, obj):
        return f"event: {kind}\ndata: {json.dumps(clean(obj))}\n\n".encode()

    def set_config(self, obj):
        with self.lock:
            self.config = self.msg("config", obj)

    def publish(self, rec):
        m = self.msg("update", rec)
        with self.lock:
            self.recent = (self.recent + [m])[-300:]
            for q in self.clients:
                q.put(m)

    def attach(self):
        q = queue.Queue()
        with self.lock:
            q.put(self.config)
            for m in self.recent:
                q.put(m)
            self.clients.add(q)
        return q

    def detach(self, q):
        with self.lock:
            self.clients.discard(q)


hub = Hub()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):  # keep the terminal for the meter lines
        pass

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            body = PAGE.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        elif path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            q = hub.attach()
            try:
                while True:
                    try:
                        m = q.get(timeout=15)
                    except queue.Empty:
                        m = b": ping\n\n"
                    self.wfile.write(m)
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                hub.detach(q)
        else:
            self.send_error(404)


def main():
    ap = d.make_parser()
    ap.add_argument("--port", type=int, default=8800)
    ap.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to open the page from another device")
    ap.add_argument("--no-browser", action="store_true", help="do not open the page")
    args = d.parse_args(ap)

    cal = d.load_cal(args.cal) if args.cal else None
    hub.set_config(dict(
        fc=args.fc, gain=args.gain, tone=args.tone, freqs=args.freq_list, avg=args.avg, min_snr=args.min_snr,
        rx1_right=args.rx1_right, label=args.label, cal_file=args.cal,
        cal_angles=[float(a) for a in cal[0]] if cal else None, cal_deltas=[float(x) for x in cal[1]] if cal else None,
        mode="wideband" if args.tone is None else ("tone, frequency-averaged" if args.freq_list else "tone")))

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f"http://{'localhost' if args.host in ('127.0.0.1', '0.0.0.0') else args.host}:{args.port}/"
    print(f"page: {url}")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        d.run(args, on_update=hub.publish)
    finally:
        server.shutdown()


if __name__ == "__main__":
    main()
