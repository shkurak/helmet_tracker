"""Small localhost dashboard for the receive-only Wi-Fi power meter."""

from __future__ import annotations

from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time


PAGE = r"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Wi-Fi bearing meter</title>
  <style>
    :root { color-scheme: dark; font-family: system-ui, sans-serif; }
    body { margin: 0; background: #101822; color: #eaf2fa; }
    main { max-width: 1100px; margin: auto; padding: 24px; }
    h1 { margin: 0 0 8px; font-size: 1.4rem; }
    .hint { color: #adbdcc; margin: 0 0 20px; }
    .card { background: #182535; border: 1px solid #31455a; border-radius: 16px;
            padding: 20px; margin: 12px 0; }
    .top { display: flex; align-items: baseline; gap: 24px; flex-wrap: wrap; }
    #heat { font-size: clamp(4rem, 12vw, 8rem); font-weight: 750; line-height: 1; }
    #label { font-size: 2rem; font-weight: 700; }
    #status { color: #adbdcc; }
    .track { height: 18px; background: #314154; border-radius: 10px;
             overflow: hidden; margin: 22px 0 8px; }
    #fill { height: 100%; width: 0; background: #69baf0;
            transition: width 0.12s linear, background 0.12s linear; }
    .metrics { display: flex; gap: 30px; flex-wrap: wrap; color: #bdcbd9; }
    .metrics strong { color: #f4f8fc; font-variant-numeric: tabular-nums; }
    canvas { width: 100%; height: 360px; display: block; }
    .warning { color: #ffad83; min-height: 1.4em; }
    .small { color: #a9b9c9; font-size: .9rem; }
  </style>
</head>
<body>
<main>
  <h1>Wi-Fi channel heat</h1>
  <p class="hint">Walk slowly and turn the Yagi. A gap means no channel burst was resolved, which may be idle airtime or a weak signal.</p>
  <section class="card">
    <div class="top"><span id="heat">--</span><span><span id="label">Waiting</span><br><span id="status">Waiting for HackRF samples</span></span></div>
    <div class="track"><div id="fill"></div></div>
    <div class="metrics">
      <span>Above floor <strong id="excess">--</strong> dB</span>
      <span>Burst <strong id="burst">--</strong> dBFS</span>
      <span>Floor <strong id="floor">--</strong> dBFS</span>
    </div>
    <p class="warning" id="warning"></p>
  </section>
  <section class="card">
    <canvas id="chart" aria-label="Live heat history over the last 60 seconds"></canvas>
    <p class="small">Last 60 seconds · Gaps are unknown, not zero. Heat is relative channel power, not distance or AP-specific RSSI.</p>
  </section>
</main>
<script>
const $ = id => document.getElementById(id);
const canvas = $('chart');
const ctx = canvas.getContext('2d');
const colors = {cold:'#69baf0', cool:'#7bd7b4', warm:'#ffca65', hot:'#ff756b'};
function category(h) {
  if (h < 20) return ['Cold', colors.cold];
  if (h < 50) return ['Cool', colors.cool];
  if (h < 80) return ['Warm', colors.warm];
  return ['Hot', colors.hot];
}
function plot(points) {
  const box = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.max(1, Math.round(box.width * dpr));
  canvas.height = Math.max(1, Math.round(box.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const w = box.width, h = box.height, left = 42, right = 14, top = 16, bottom = 28;
  const x0 = left, y0 = top, pw = w-left-right, ph = h-top-bottom;
  ctx.clearRect(0, 0, w, h);
  ctx.font = '12px system-ui';
  ctx.textBaseline = 'middle';
  for (const level of [0,25,50,75,100]) {
    const y = y0 + ph * (1 - level/100);
    ctx.strokeStyle = '#35506a'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x0,y); ctx.lineTo(x0+pw,y); ctx.stroke();
    ctx.fillStyle = '#a9b9c9'; ctx.fillText(String(level),4,y);
  }
  const now = points.length ? points[points.length-1].t : 60;
  const start = Math.max(0, now-60);
  ctx.fillStyle = '#a9b9c9'; ctx.fillText('-60 s',x0,h-9);
  ctx.fillText('now',Math.max(x0,x0+pw-26),h-9);
  const visible = points.filter(p => p.t >= start);
  if (!visible.length) return;
  const x = p => x0 + pw * (1-(now-p.t)/60);
  const y = p => y0 + ph * (1-p.heat/100);
  let drawing = false;
  ctx.beginPath();
  for (const p of visible) {
    if (p.heat === null) { drawing = false; continue; }
    if (drawing) ctx.lineTo(x(p),y(p));
    else ctx.moveTo(x(p),y(p));
    drawing = true;
  }
  ctx.strokeStyle = '#ffbd69'; ctx.lineWidth = 3; ctx.stroke();
  const last = visible[visible.length-1];
  if (last.heat !== null) {
    ctx.beginPath(); ctx.arc(x(last),y(last),5,0,Math.PI*2);
    ctx.fillStyle = '#fff2cf'; ctx.fill();
  }
}
async function refresh() {
  try {
    const response = await fetch('/data', {cache:'no-store'});
    if (!response.ok) throw new Error('HTTP '+response.status);
    const data = await response.json();
    const p = data.latest;
    if (p) {
      const detected = p.heat !== null;
      const [label,color] = detected ? category(p.heat) : ['No clear burst', '#a9b9c9'];
      $('heat').textContent = detected ? Math.round(p.heat) : '--';
      $('heat').style.color = color;
      $('label').textContent = label;
      $('label').style.color = color;
      $('fill').style.width = detected ? p.heat.toFixed(1)+'%' : '0%';
      $('fill').style.background = color;
      $('excess').textContent = p.excess.toFixed(1);
      $('burst').textContent = p.burst.toFixed(1);
      $('floor').textContent = p.floor.toFixed(1);
      const age = Math.max(0,(data.now-p.t)).toFixed(1);
      $('status').textContent = detected
        ? data.frequency_mhz+' MHz · updated '+age+' s ago'
        : data.frequency_mhz+' MHz · idle airtime or signal too weak · updated '+age+' s ago';
      $('warning').textContent = p.clipped > 0.1 ? 'Input clipping: reduce HackRF gain before comparing positions.' : '';
    }
    plot(data.points);
  } catch (error) { $('status').textContent = 'Connection lost: '+error.message; }
}
refresh(); setInterval(refresh, 100);
window.addEventListener('resize', refresh);
</script>
</body>
</html>"""


class MeasurementStore:
    def __init__(self, frequency_mhz: float):
        self.frequency_mhz = frequency_mhz
        self.started = time.monotonic()
        self.points: deque[dict] = deque(maxlen=1500)
        self.lock = threading.Lock()

    def add(self, heat: float | None, excess: float, burst: float, floor: float, clipped: float) -> None:
        point = {
            "t": round(time.monotonic() - self.started, 3),
            "heat": None if heat is None else round(heat, 2),
            "excess": round(excess, 2),
            "burst": round(burst, 2),
            "floor": round(floor, 2),
            "clipped": round(clipped, 4),
        }
        with self.lock:
            self.points.append(point)

    def snapshot(self) -> bytes:
        with self.lock:
            points = list(self.points)
        return json.dumps({
            "frequency_mhz": self.frequency_mhz,
            "now": round(time.monotonic() - self.started, 3),
            "latest": points[-1] if points else None,
            "points": points,
        }, separators=(",", ":")).encode("utf-8")


def start_dashboard(port: int, frequency_mhz: float) -> tuple[ThreadingHTTPServer, MeasurementStore]:
    store = MeasurementStore(frequency_mhz)

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            if self.path == "/":
                body = PAGE.encode("utf-8")
                content_type = "text/html; charset=utf-8"
            elif self.path == "/data":
                body = store.snapshot()
                content_type = "application/json; charset=utf-8"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format: str, *args: object) -> None:
            pass

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, store
