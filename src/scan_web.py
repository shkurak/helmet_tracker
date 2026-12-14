#!/usr/bin/env python3
"""Live mobile web HUD & touch-button panel for `head_app.py scan --panel web[:PORT]`.

Drop-in replacement for the MSP OSD + CRSF radio buttons (`Panel`) when the analog goggles OSD
is not connected. Serves a high-contrast mobile page on `http://<pi-ip>:8080` showing live
bearing, elevation, 2D reticle, 4-antenna bars (L/C/R/U), BMI160 IMU, Pi UTC clock, and big
touch buttons for B1 (next source), B2 (lock/search), and timestamped field log marks.

Standard library only (zero extra packages).
"""
import datetime
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

SHOW_SIGN = -1  # matches head_app.SHOW_SIGN: + / > = source to the right (turn right)
ARROWS = (1, 7, 15, 25)
FOV_HALF = 45.0


def _finite(v):
    if v is None:
        return None
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def _fmt_utc(ts):
    dt = datetime.datetime.fromtimestamp(ts, tz=datetime.timezone.utc)
    return dt.strftime('%H:%M:%S.') + f'{dt.microsecond // 100000:1d} UTC'


PAGE = r'''<!doctype html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Helmet DF HUD</title>
<style>
:root{
  --bg:#0a0e14;--card:#131a24;--border:#253142;--fg:#f1f5f9;--muted:#94a3b8;
  --green:#22c55e;--amber:#f59e0b;--cyan:#38bdf8;--red:#ef4444;--purple:#a855f7;
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;padding:10px;background:var(--bg);color:var(--fg);font-family:system-ui,-apple-system,sans-serif;max-width:600px;margin-inline:auto}
.top{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:8px;font-size:13px;color:var(--muted)}
.badge{display:inline-block;padding:3px 9px;border-radius:99px;font-weight:700;font-size:13px;letter-spacing:.4px;background:#1e293b;color:var(--fg)}
.b-lock{background:#14532d;color:#86efac}
.b-search{background:#1e3a5f;color:#93c5fd}
.b-side{background:#581c87;color:#e9d5ff}
.b-up{background:#78350f;color:#fde68a}
.b-weak{background:#7f1d1d;color:#fecaca}
.b-off{background:#991b1b;color:#fff}
.card{background:var(--card);border:1px solid var(--border);border-radius:12px;padding:10px;margin-bottom:10px}
.hud-banner{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:18px;font-weight:700;text-align:center;color:var(--muted);letter-spacing:1px;min-height:24px}
.big-row{display:grid;grid-template-columns:1.35fr 1fr;gap:8px;align-items:center;margin:6px 0}
.big-box{background:#0b111a;border:1px solid var(--border);border-radius:10px;padding:10px 6px;text-align:center}
.big-lbl{font-size:11px;text-transform:uppercase;letter-spacing:1px;color:var(--muted)}
.big-val{font-size:44px;font-weight:800;line-height:1.05;font-variant-numeric:tabular-nums;margin:4px 0}
.big-sub{font-size:14px;font-weight:700;min-height:18px}
.c-on{color:var(--green)} .c-left{color:var(--cyan)} .c-right{color:var(--amber)} .c-warn{color:var(--purple)} .c-err{color:var(--red)}
.reticle-wrap{display:flex;justify-content:center;margin:4px 0 2px}
svg.reticle{width:100%;max-width:420px;height:150px;background:#070b11;border:1px solid var(--border);border-radius:10px}
.btn-row{display:grid;grid-template-columns:1.3fr 1fr;gap:10px;margin-bottom:8px}
button{border:0;border-radius:10px;padding:15px 10px;font-size:18px;font-weight:800;color:#fff;cursor:pointer;touch-action:manipulation}
button:active{transform:scale(.97);filter:brightness(1.1)}
.btn-lock{background:#16a34a}
.btn-unlock{background:#d97706}
.btn-next{background:#2563eb}
.mark-row{display:flex;gap:6px;flex-wrap:wrap}
.btn-mark{flex:1;min-width:74px;padding:9px 6px;font-size:13px;font-weight:700;background:#334155;color:#e2e8f0;border-radius:8px}
.ant-grid{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:6px}
.ant{background:#0b111a;border:1px solid var(--border);border-radius:8px;padding:6px;text-align:center}
.ant-name{font-size:12px;font-weight:700;color:var(--muted)}
.bar-bg{height:58px;background:#1e293b;border-radius:5px;display:flex;align-items:flex-end;overflow:hidden;margin:4px 8px}
.bar-fill{width:100%;background:var(--cyan);transition:height .08s linear}
.ant-db{font-size:14px;font-weight:700;font-variant-numeric:tabular-nums}
.kv{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;font-size:12px;color:var(--muted);margin-top:6px;font-variant-numeric:tabular-nums}
.kv b{color:var(--fg)}
.src-list{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:13px;line-height:1.5;margin-top:4px}
.src-item{padding:3px 6px;border-radius:5px}
.src-sel{background:#1e3a5f;color:#fff;font-weight:700}
.foot{font-size:11px;color:var(--muted);text-align:center;margin-top:4px;word-break:break-all}
</style></head><body>
<div class="top">
  <div><span id="badge" class="badge">CONNECTING</span> <span id="tgt"></span></div>
  <div id="utc">--:--:--.- UTC</div>
</div>

<div class="card">
  <div id="banner" class="hud-banner">START</div>
  <div class="big-row">
    <div class="big-box">
      <div class="big-lbl">Bearing (+ right / - left)</div>
      <div id="azVal" class="big-val">--</div>
      <div id="azDir" class="big-sub">&nbsp;</div>
    </div>
    <div class="big-box">
      <div class="big-lbl">Elevation</div>
      <div id="elVal" class="big-val">--</div>
      <div id="elDir" class="big-sub">&nbsp;</div>
    </div>
  </div>
  <div class="reticle-wrap">
    <svg class="reticle" viewBox="-100 -55 200 110">
      <line x1="-100" y1="0" x2="100" y2="0" stroke="#253142" stroke-width="1"/>
      <line x1="0" y1="-55" x2="0" y2="55" stroke="#253142" stroke-width="1"/>
      <line x1="-50" y1="-5" x2="-50" y2="5" stroke="#334155" stroke-width="1"/>
      <line x1="50" y1="-5" x2="50" y2="5" stroke="#334155" stroke-width="1"/>
      <circle cx="0" cy="0" r="10" fill="none" stroke="#334155" stroke-width="1" stroke-dasharray="3 3"/>
      <text x="-94" y="-42" fill="#64748b" font-size="9">-45° L</text>
      <text x="64" y="-42" fill="#64748b" font-size="9">+45° R</text>
      <text x="-12" y="-43" fill="#64748b" font-size="9">UP</text>
      <text x="-14" y="50" fill="#64748b" font-size="9">DN</text>
      <g id="dot" visibility="hidden">
        <circle cx="0" cy="0" r="9" fill="#22c55e" fill-opacity="0.28" stroke="#22c55e" stroke-width="2"/>
        <circle cx="0" cy="0" r="3" fill="#fff"/>
      </g>
      <text id="retMsg" x="0" y="5" text-anchor="middle" fill="#94a3b8" font-size="14" font-weight="700"></text>
    </svg>
  </div>
</div>

<div class="btn-row">
  <button id="btnB2" class="btn-lock" onclick="toggleLock()">LOCK (B2)</button>
  <button class="btn-next" onclick="pressB1()">NEXT (B1)</button>
</div>

<div class="card">
  <div class="big-lbl" style="margin-bottom:5px">Field Sync Marks (writes UTC timestamp into JSONL log)</div>
  <div class="mark-row">
    <button class="btn-mark" onclick="mark('GROUND_AIM')">GROUND AIM</button>
    <button class="btn-mark" onclick="mark('SYNC')">SYNC</button>
    <button class="btn-mark" onclick="mark('LEG1_360')">LEG1</button>
    <button class="btn-mark" onclick="mark('LEG2_EL')">LEG2</button>
    <button class="btn-mark" onclick="mark('LEG3_FLY')">LEG3</button>
  </div>
  <div id="markMsg" style="font-size:12px;color:#86efac;margin-top:4px;min-height:16px"></div>
</div>

<div class="card">
  <div class="big-lbl">4-Antenna SNR (L / C / R / U)</div>
  <div class="ant-grid">
    <div class="ant"><div class="ant-name">L (az1)</div><div class="bar-bg"><div id="bL" class="bar-fill" style="height:0%"></div></div><div id="vL" class="ant-db">--</div></div>
    <div class="ant"><div class="ant-name">C (0°)</div><div class="bar-bg"><div id="bC" class="bar-fill" style="height:0%"></div></div><div id="vC" class="ant-db">--</div></div>
    <div class="ant"><div class="ant-name">R (az0)</div><div class="bar-bg"><div id="bR" class="bar-fill" style="height:0%"></div></div><div id="vR" class="ant-db">--</div></div>
    <div class="ant"><div class="ant-name">U (+25°)</div><div class="bar-bg"><div id="bU" class="bar-fill" style="height:0%"></div></div><div id="vU" class="ant-db">--</div></div>
  </div>
  <div class="kv">
    <div>Gain: <b id="kGain">--</b></div>
    <div>Res: <b id="kRes">--</b></div>
    <div>LO off: <b id="kLo">--</b></div>
    <div>Hdg: <b id="kHdg">--</b></div>
    <div>Pitch: <b id="kPit">--</b></div>
    <div>IMU: <b id="kImu">--</b></div>
  </div>
</div>

<div class="card">
  <div class="big-lbl">Detected Sources (latest sweep)</div>
  <div id="srcs" class="src-list">waiting for sweep...</div>
</div>

<div id="foot" class="foot">log: --</div>

<script>
let b2State = 0;
let busy = false;

function pressB1(){ fetch('/api/b1').catch(()=>{}); }
function toggleLock(){
  const next = b2State ? 0 : 1;
  fetch('/api/b2?v=' + next).then(r=>r.json()).then(d=>{ b2State = d.b2; updateBtn(); }).catch(()=>{});
}
function mark(lbl){
  fetch('/api/mark?label=' + encodeURIComponent(lbl))
    .then(r=>r.json())
    .then(d=>{ document.getElementById('markMsg').textContent = 'Marked ' + d.label + ' @ ' + d.utc; })
    .catch(()=>{});
}
function updateBtn(){
  const b = document.getElementById('btnB2');
  if(b2State){ b.textContent = 'UNLOCK / SEARCH'; b.className = 'btn-unlock'; }
  else { b.textContent = 'LOCK TARGET (B2)'; b.className = 'btn-lock'; }
}
function setBar(barId, valId, snr){
  const elB = document.getElementById(barId), elV = document.getElementById(valId);
  if(snr === null || snr === undefined){ elB.style.height='0%'; elV.textContent='--'; return; }
  const pct = Math.max(0, Math.min(100, (snr / 35) * 100));
  elB.style.height = pct.toFixed(0) + '%';
  elB.style.background = snr >= 10 ? '#22c55e' : (snr >= 3 ? '#38bdf8' : '#64748b');
  elV.textContent = snr.toFixed(1);
}
function render(s){
  b2State = s.b2 ? 1 : 0;
  updateBtn();
  document.getElementById('utc').textContent = s.utc || '--';
  document.getElementById('banner').textContent = s.text || '';
  document.getElementById('tgt').textContent = s.target || '';
  document.getElementById('foot').textContent = 'log: ' + (s.log_path || '--') + '  |  age ' + (s.age_s !== null ? s.age_s.toFixed(1) + 's' : '--');

  const badge = document.getElementById('badge');
  const st = s.state || 'SEARCH';
  badge.textContent = st;
  badge.className = 'badge ' + (
    st === 'LOCKED' ? 'b-lock' :
    st === 'SIDE' ? 'b-side' :
    st === 'UP' ? 'b-up' :
    st === 'WEAK' ? 'b-weak' : 'b-search'
  );

  const azVal = document.getElementById('azVal'), azDir = document.getElementById('azDir');
  const elVal = document.getElementById('elVal'), elDir = document.getElementById('elDir');
  const dot = document.getElementById('dot'), retMsg = document.getElementById('retMsg');

  if(st === 'LOCKED' && s.disp_brg !== null){
    const b = s.disp_brg;
    const sign = b >= 0 ? '+' : '';
    azVal.textContent = sign + b.toFixed(0) + '°';
    if(Math.abs(b) <= 2.5){
      azVal.className = 'big-val c-on'; azDir.className = 'big-sub c-on'; azDir.textContent = 'ON TARGET';
    } else if(b < 0){
      const arr = Math.abs(b)>25?'<<<<':Math.abs(b)>15?'<<<':Math.abs(b)>7?'<<':'<';
      azVal.className = 'big-val c-left'; azDir.className = 'big-sub c-left'; azDir.textContent = arr + ' TURN LEFT';
    } else {
      const arr = b>25?'>>>>':b>15?'>>>':b>7?'>>':'>';
      azVal.className = 'big-val c-right'; azDir.className = 'big-sub c-right'; azDir.textContent = 'TURN RIGHT ' + arr;
    }

    if(s.el_deg !== null){
      const e = s.el_deg;
      elVal.textContent = (e >= 0 ? '+' : '') + e.toFixed(0) + '°';
      if(s.el_cue === 'U'){ elVal.className='big-val c-right'; elDir.className='big-sub c-right'; elDir.textContent='▲ UP'; }
      else if(s.el_cue === 'D'){ elVal.className='big-val c-left'; elDir.className='big-sub c-left'; elDir.textContent='▼ DOWN'; }
      else { elVal.className='big-val c-on'; elDir.className='big-sub c-on'; elDir.textContent='— LEVEL'; }
    } else {
      elVal.textContent = s.el_cue || '--'; elVal.className='big-val'; elDir.textContent = 'no el';
    }

    const cx = Math.max(-92, Math.min(92, (b / 45.0) * 92));
    const cy = s.el_deg !== null ? Math.max(-46, Math.min(46, (-s.el_deg / 35.0) * 46)) : 0;
    dot.setAttribute('transform', 'translate(' + cx.toFixed(1) + ',' + cy.toFixed(1) + ')');
    dot.setAttribute('visibility', 'visible');
    retMsg.textContent = '';
  } else {
    dot.setAttribute('visibility', 'hidden');
    if(st === 'SIDE'){
      azVal.textContent='SIDE'; azVal.className='big-val c-warn'; azDir.className='big-sub c-warn'; azDir.textContent='BEHIND / SIDELOBE';
      elVal.textContent='--'; elVal.className='big-val'; elDir.textContent='TURN TO FIND';
      retMsg.textContent='SIDE — TURN AROUND';
    } else if(st === 'UP'){
      azVal.textContent='UP'; azVal.className='big-val c-right'; azDir.className='big-sub c-right'; azDir.textContent='OVERHEAD';
      elVal.textContent='▲▲'; elVal.className='big-val c-right'; elDir.className='big-sub c-right'; elDir.textContent='HIGH ABOVE';
      retMsg.textContent='OVERHEAD (+35°..+90°)';
    } else if(st === 'WEAK'){
      azVal.textContent='WEAK'; azVal.className='big-val c-err'; azDir.className='big-sub c-err'; azDir.textContent='LOW SIGNAL';
      elVal.textContent='--'; elVal.className='big-val'; elDir.textContent='';
      retMsg.textContent='WEAK SIGNAL';
    } else {
      azVal.textContent='--'; azVal.className='big-val'; azDir.textContent='SEARCH MODE';
      elVal.textContent='--'; elVal.className='big-val'; elDir.textContent='';
      retMsg.textContent = s.text || 'SCANNING...';
    }
  }

  const a = s.ants || {};
  setBar('bL','vL', a.L); setBar('bC','vC', a.C); setBar('bR','vR', a.R); setBar('bU','vU', a.U);
  document.getElementById('kGain').textContent = s.gain !== null ? (s.gain + ' dB') : '--';
  document.getElementById('kRes').textContent = s.res_db !== null ? (s.res_db.toFixed(2) + ' dB') : '--';
  document.getElementById('kLo').textContent = s.lo_off !== null ? ((s.lo_off >= 0 ? '+' : '') + s.lo_off.toFixed(0) + ' MHz') : '--';
  const imu = s.imu || {};
  document.getElementById('kHdg').textContent = imu.heading !== undefined && imu.heading !== null ? (imu.heading.toFixed(1) + '°') : '--';
  document.getElementById('kPit').textContent = imu.pitch !== undefined && imu.pitch !== null ? (imu.pitch.toFixed(1) + '°') : '--';
  document.getElementById('kImu').textContent = imu.ok === true ? 'OK' : (imu.ok === false ? 'CAL' : '--');

  const srcsEl = document.getElementById('srcs');
  if(!s.sources || !s.sources.length){
    srcsEl.textContent = 'none yet';
  } else {
    srcsEl.innerHTML = s.sources.map((x, idx) => {
      const sel = (s.target_mhz && Math.abs(x.mhz - s.target_mhz) < 2) ? ' src-sel' : '';
      const k = (x.kind === 'fpv' ? 'FPV  ' : x.kind === 'mav' ? 'MAVIC' : x.kind.toUpperCase());
      const ch = x.channel ? (' ' + x.channel) : '';
      return '<div class="src-item' + sel + '">' + (idx+1) + '. ' + k + ' ' + x.mhz.toFixed(1) + ' MHz' + ch + '  lvl ' + (x.level ?? '--') + ' dB</div>';
    }).join('');
  }
}

function poll(){
  if(busy) return;
  busy = true;
  fetch('/api/state', {cache:'no-store'})
    .then(r=>r.json())
    .then(render)
    .catch(()=>{
      const b = document.getElementById('badge');
      b.textContent = 'DISCONNECTED'; b.className = 'badge b-off';
    })
    .finally(()=>{ busy = false; });
}
setInterval(poll, 100);
poll();
</script>
</body></html>
'''


class WebPanel:
    """Drop-in HTTP web HUD & virtual B1/B2 button panel for `head_app.py scan --panel web[:PORT]`."""

    def __init__(self, port=8080, host='0.0.0.0'):
        self.port_num = int(port)
        self.host = host
        self.live_fn = None
        self.tilt = lambda: None
        self.snap = False
        self.errors = 0

        self._lock = threading.Lock()
        self.n1 = 0
        self._n1_used = 0
        self.b2 = 0

        self.text = 'START'
        self.row2 = ''
        self.state = 'SEARCH'
        self.disp_brg = None
        self.el_deg = None
        self.el_cue = ''
        self.target = ''
        self.target_mhz = None
        self.ants = dict(L=None, C=None, R=None, U=None)
        self.gain = None
        self.res_db = None
        self.lo_off = None
        self.imu = {}
        self.sources = []
        self.log_path = ''
        self._log_fn = None
        self._last_upd = time.monotonic()

        panel = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _send(self, body, ctype='application/json; charset=utf-8', code=200):
                b = body.encode('utf-8') if isinstance(body, str) else body
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(b)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                u = urlparse(self.path)
                q = {k: v[0] for k, v in parse_qs(u.query).items()}
                if u.path == '/':
                    return self._send(PAGE, 'text/html; charset=utf-8')
                if u.path == '/api/state':
                    return self._send(json.dumps(panel.snapshot()))
                if u.path == '/api/b1':
                    with panel._lock:
                        panel.n1 += 1
                        n1 = panel.n1
                    print(f'[web] B1 press ({n1})', flush=True)
                    return self._send(json.dumps(dict(ok=True, n1=n1)))
                if u.path == '/api/b2':
                    with panel._lock:
                        if 'v' in q:
                            panel.b2 = 1 if q['v'] in ('1', 'true', 'on') else 0
                        else:
                            panel.b2 ^= 1
                        b2 = panel.b2
                    print(f'[web] B2 = {b2}', flush=True)
                    return self._send(json.dumps(dict(ok=True, b2=b2)))
                if u.path == '/api/mark':
                    lbl = (q.get('label') or 'MARK')[:32]
                    ts = panel.add_mark(lbl)
                    return self._send(json.dumps(dict(ok=True, label=lbl, t=round(ts, 3), utc=_fmt_utc(ts))))
                self._send('not found', 'text/plain', 404)

        class _ReuseServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        self._server = _ReuseServer((self.host, self.port_num), _Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        print(f'web panel: http://helmet.local:{self.port_num} (or http://<pi-ip>:{self.port_num})', flush=True)

    def buttons(self):
        with self._lock:
            n1, b2 = self.n1, self.b2
        new, self._n1_used = n1 - self._n1_used, n1
        return new, b2, True

    def show(self, *lines, el=''):
        txt = (lines[0] if lines else '').strip().upper()
        with self._lock:
            self.text = txt
            self._last_upd = time.monotonic()
            if txt.startswith('SIDE'):
                self.state = 'SIDE'
                self.disp_brg = None
            elif txt.startswith('UP'):
                self.state = 'UP'
                self.disp_brg = None
            elif txt.startswith('WEAK'):
                self.state = 'WEAK'
                self.disp_brg = None
            elif txt.startswith('LOCK'):
                self.state = 'LOCKED'
            elif txt.startswith('SCAN') or txt.startswith('NONE') or ':' in txt[:5]:
                self.state = 'SEARCH'
                self.disp_brg = None
            if el:
                self.el_cue = el[:1]

    def big(self, text, small=''):
        self.show(text)

    def final(self, text, small=''):
        self.snap = True
        self.show(text)

    def set_row2(self, text=None):
        with self._lock:
            self.row2 = '' if text is None else str(text)

    def align(self, col, row):
        with self._lock:
            self.text = f'ALIGN X:{int(col):2d} Y:{int(row):2d}'

    def set_center(self, col, row, save=False):
        pass

    def lock(self, brg, small='', el='', elev=None):
        disp = SHOW_SIGN * float(brg)
        n = sum(abs(disp) > t for t in ARROWS)
        left, right = ('<' * n, '') if disp < 0 else ('', '>' * n)
        e = el[:1] if el else ''
        txt = f'ON {disp:+.0f} {e}' if n == 0 else f'{left} {disp:+.0f} {right} {e}'
        with self._lock:
            self.state = 'LOCKED'
            self.disp_brg = round(disp, 1)
            self.el_cue = e
            self.text = txt.strip()
            self._last_upd = time.monotonic()

    def flush(self, timeout=1.0):
        pass

    def close(self):
        try:
            self._server.shutdown()
            self._server.server_close()
        except Exception:
            pass

    def add_mark(self, label):
        ts = time.time()
        fn = self._log_fn
        if fn is not None:
            fn(mode='mark', label=label)
        print(f'[web] MARK {label} @ {_fmt_utc(ts)}', flush=True)
        return ts

    def wrap_log(self, log_fn):
        """Wrap `head_app.logger('scan')` so every sweep/lock record updates the live web HUD."""
        self._log_fn = log_fn
        self.log_path = getattr(log_fn, 'path', '')

        def _wrapped(**k):
            log_fn(**k)
            self._on_log(k)

        _wrapped.path = self.log_path
        return _wrapped

    def _on_log(self, rec):
        mode = rec.get('mode')
        now = time.monotonic()
        with self._lock:
            self._last_upd = now
            if mode == 'scan_sweep':
                srcs = rec.get('sources') or []
                self.sources = [
                    dict(
                        kind=s.get('kind', ''),
                        mhz=float(s.get('mhz', 0.0)),
                        channel=s.get('channel') or '',
                        level=_finite(s.get('level')),
                        band_snr=_finite(s.get('band_snr')),
                    )
                    for s in srcs
                    if s.get('kind') == 'mav'
                    or (s.get('kind') == 'fpv' and ((_finite(s.get('band_snr')) or 0.0) >= 6.0))
                ]
                if 'gain' in rec:
                    self.gain = rec['gain']
            elif mode == 'scan_lock':
                kind = rec.get('kind', '')
                mhz = _finite(rec.get('mhz'))
                if mhz is not None:
                    self.target_mhz = mhz
                    self.target = f"{'F' if kind == 'fpv' else 'M'} {mhz:.1f} MHz"
                if 'gain' in rec:
                    self.gain = rec['gain']
                if 'res_db' in rec:
                    self.res_db = _finite(rec['res_db'])
                if 'lo_off' in rec:
                    self.lo_off = _finite(rec['lo_off'])
                if 'imu' in rec and isinstance(rec['imu'], dict):
                    self.imu = dict(rec['imu'])

                # 4-antenna SNRs: az0 = R, az1 = L, c = C, el = U
                r_snr = _finite(rec.get('snr1'))
                l_snr = _finite(rec.get('snr2'))
                c_snr = _finite(rec.get('snr_c'))
                u_snr = _finite(rec.get('snr_el'))
                if r_snr is not None:
                    self.ants['R'] = r_snr
                if l_snr is not None:
                    self.ants['L'] = l_snr
                if c_snr is not None:
                    self.ants['C'] = c_snr
                if u_snr is not None:
                    self.ants['U'] = u_snr

                el_sh = _finite(rec.get('el_shown'))
                if el_sh is not None:
                    self.el_deg = round(el_sh, 1)
                elif rec.get('weak'):
                    self.el_deg = None

                if rec.get('overhead'):
                    self.state = 'UP'
                    self.disp_brg = None
                elif rec.get('sidelobe'):
                    self.state = 'SIDE'
                    self.disp_brg = None
                elif rec.get('weak') and not rec.get('acquiring'):
                    self.state = 'WEAK'
                    self.disp_brg = None
                elif _finite(rec.get('shown')) is not None:
                    self.state = 'LOCKED'
                    self.disp_brg = round(SHOW_SIGN * float(rec['shown']), 1)

    def snapshot(self):
        # Pull 200 Hz IMU-compensated bearing if locked & tracker active
        live = None
        fn = self.live_fn
        if fn is not None:
            try:
                live = fn()
            except Exception:
                live = None
        now_wall = time.time()
        now_mono = time.monotonic()
        with self._lock:
            disp_brg = self.disp_brg
            el_cue = self.el_cue
            if live is not None and self.state == 'LOCKED':
                disp_brg = round(SHOW_SIGN * float(live[0]), 1)
                if len(live) > 1 and live[1]:
                    el_cue = str(live[1])[:1]
            return dict(
                utc=_fmt_utc(now_wall),
                t=round(now_wall, 3),
                age_s=round(now_mono - self._last_upd, 2),
                state=self.state,
                text=self.text,
                row2=self.row2,
                b2=self.b2,
                disp_brg=disp_brg,
                el_deg=self.el_deg,
                el_cue=el_cue,
                target=self.target,
                target_mhz=self.target_mhz,
                ants=dict(self.ants),
                gain=self.gain,
                res_db=self.res_db,
                lo_off=self.lo_off,
                imu=dict(self.imu),
                sources=list(self.sources),
                log_path=self.log_path,
            )
