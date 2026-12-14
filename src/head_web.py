#!/usr/bin/env python3
"""Control page for the helmet head: http://helmet.local:8080 (laptop or phone on the same Wi-Fi / hotspot).

Buttons run head_app.py (cal / run / fixed) or c3.py (driver off, set zero) as child processes; only one at a time,
since each drives the C3 SPI link or the Pluto. Fixed (25 Nov): the 3-antenna helmet, newest curve + elevation cal,
the side shown large. The page shows the child's output live. Stop = Ctrl-C to the child (head_app stops the pan).
Standard library only.

    python3 src/head_web.py [--port 8080]
"""
import argparse
import collections
import glob
import html
import json
import os
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)            # repo root: the children run there, so their logs/ and cal/ paths match
if os.path.isdir(os.path.join(HERE, 'cal')):
    ROOT = HERE                         # the Pi: files flat in ~/mavic_finder, cal/ and logs/ beside them
lines = collections.deque(maxlen=300)
proc = None
proc_name = ''
lock = threading.Lock()


def latest_cal():
    """(path, peak SNR) of the newest timestamped head_curve file, or (None, None)."""
    fs = sorted(glob.glob(os.path.join(ROOT, 'cal', 'head_curve_[0-9]*_[0-9][0-9][0-9][0-9].json')))
    if not fs:
        return None, None
    try:
        with open(fs[-1]) as fh:
            return os.path.relpath(fs[-1], ROOT), json.load(fh).get('peak_snr')
    except Exception:
        return os.path.relpath(fs[-1], ROOT), None


def last_side():
    """The big word of the fixed-mode page: the side from the newest FIXED line, WEAK, ... (no reading yet) or -."""
    if proc is None or proc.poll() is not None:
        return '-'
    for l in reversed(list(lines)):
        if l.startswith('FIXED '):
            if 'bearing' in l:
                return l[6:].split('bearing')[0].strip().replace(' / ', '\n')     # side, then up / straight / down
            if 'WEAK' in l:
                return 'WEAK'
        if l.startswith('---'):         # the start line of this run: no reading yet
            break
    return '...'


def newest(pattern):
    fs = sorted(glob.glob(os.path.join(ROOT, 'cal', pattern)))
    return os.path.relpath(fs[-1], ROOT) if fs else None


def start(name, argv):
    global proc, proc_name
    with lock:
        if proc and proc.poll() is None:
            return f'busy: {proc_name} is running, stop it first'
        lines.append(f'--- {time.strftime("%H:%M:%S")} {name}: {" ".join(argv)}')
        # SIGINT back to default in the child: started with nohup/&, it would inherit "ignored" and Stop would do nothing
        proc = subprocess.Popen(['python3', '-u', os.path.join(HERE, argv[0])] + argv[1:], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, bufsize=1, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        proc_name = name
        p = proc

    def pump():
        for l in p.stdout:
            lines.append(l.rstrip())
        lines.append(f'--- {name} ended (code {p.wait()})')
    threading.Thread(target=pump, daemon=True).start()
    return f'started {name}'


def stop():
    """Ctrl-C to the child (head_app stops the pan itself); if it is still there after 3 s, kill it and send the C3 's'."""
    with lock:
        p = proc
    if not p or p.poll() is not None:
        return 'nothing running'
    p.send_signal(signal.SIGINT)
    try:
        p.wait(3)
        return f'stopped {proc_name}'
    except subprocess.TimeoutExpired:
        p.kill()
        p.wait()
        subprocess.run(['python3', os.path.join(HERE, 'c3.py'), 's'], cwd=ROOT, capture_output=True, timeout=10)
        lines.append('--- killed; sent s to the C3')
        return f'killed {proc_name}'


PAGE = '''<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Helmet head</title><style>
body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
button{font-size:18px;padding:12px 14px;margin:4px 2px;border-radius:8px;border:0;background:#2a6;color:#fff}
button.stop{background:#c33} button.grey{background:#555}
input{font-size:18px;width:70px;padding:6px;background:#222;color:#eee;border:1px solid #555}
fieldset{border:1px solid #444;border-radius:8px;margin:10px 0}
#st{font-size:20px;margin:8px 0} pre{background:#000;padding:8px;font-size:13px;height:45vh;overflow:auto;white-space:pre-wrap}
</style></head><body>
<div id="st">...</div>
<button class="stop" onclick="act('stop')">STOP</button>
<fieldset><legend>1. Pan zero (base forward)</legend>
<button class="grey" onclick="act('free')">Driver off</button> turn the platform to the front by hand, then
<button class="grey" onclick="act('zero')">Driver on + zero</button></fieldset>
<fieldset><legend>2. Calibrate (source straight ahead, don't touch ~3 min)</legend>
distance m <input id="dist" value="10"> height m <input id="dh" value="0"><br>
<button onclick="act('cal','&dist='+v('dist')+'&dh='+v('dh'))">Calibrate</button></fieldset>
<fieldset><legend>3. Search and lock</legend>
<span id="cal">cal: -</span><br>threshold dB <input id="thr" value="">
<label><input type="checkbox" id="noimu" style="width:auto"> no IMU</label>
<button onclick="act('run','&thr='+v('thr')+(document.getElementById('noimu').checked?'&noimu=1':''))">Search</button></fieldset>
<fieldset><legend>4. Fixed helmet: left / right (3 antennas, HackRF tone 5820)</legend>
<button onclick="act('fixed')">Fixed: left/right</button>
<div id="side" style="font-size:56px;font-weight:bold;text-align:center;margin:8px 0;white-space:pre-line">-</div></fieldset>
<pre id="log"></pre>
<script>
function v(id){return encodeURIComponent(document.getElementById(id).value)}
function act(a,q){fetch('/act?a='+a+(q||'')).then(r=>r.text()).then(t=>{document.getElementById('st').textContent=t;poll()})}
let thrCal=null;
function poll(){fetch('/status').then(r=>r.json()).then(s=>{
 document.getElementById('st').textContent=s.running?('RUNNING: '+s.name):'idle';
 document.getElementById('cal').textContent='cal: '+(s.cal||'none yet')+(s.peak?'  (peak SNR '+s.peak.toFixed(1)+')':'');
 if(s.cal!==thrCal){document.getElementById('thr').value=s.thr||'';thrCal=s.cal}   // refill when a new cal appears
 const l=document.getElementById('log'),end=l.scrollTop+l.clientHeight>=l.scrollHeight-5;
 l.textContent=s.lines.join('\\n'); if(end)l.scrollTop=l.scrollHeight;
 })}
// 25 Nov: the side has its own small poll every 0.2 s (the 1 s poll of 120 log lines added up to 1 s of lag)
let sideBusy=false;
function pollSide(){if(sideBusy)return;sideBusy=true;fetch('/side').then(r=>r.json()).then(s=>{
 document.getElementById('side').textContent=s.side;}).catch(()=>{}).finally(()=>{sideBusy=false})}
setInterval(poll,1000);poll();setInterval(pollSide,200);
</script></body></html>'''


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, ctype='text/plain; charset=utf-8'):
        b = body.encode()
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(b)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == '/':
            return self.send(PAGE, 'text/html; charset=utf-8')
        if u.path == '/status':
            cal, peak = latest_cal()
            thr = round(max(12, peak - 15)) if peak else None
            running = proc is not None and proc.poll() is None
            return self.send(json.dumps(dict(running=running, name=proc_name if running else '', cal=cal, peak=peak,
                                             thr=thr, lines=list(lines)[-120:])), 'application/json')
        if u.path == '/side':
            return self.send(json.dumps(dict(side=last_side())), 'application/json')
        if u.path == '/act':
            a = q.get('a')
            try:
                if a == 'stop':
                    return self.send(stop())
                if a == 'free':
                    return self.send(start('driver off', ['c3.py', 'h 0', 'e0']))
                if a == 'zero':
                    return self.send(start('zero', ['c3.py', 'e1', 'z', '?']))
                if a == 'cal':
                    return self.send(start('calibrate', ['head_app.py', 'cal', '--src-dist', str(float(q['dist'])),
                                                         '--src-dh', str(float(q['dh']))]))
                if a == 'fixed':
                    cal = newest('head_curve_[0-9]*_[0-9][0-9][0-9][0-9].json')
                    el = newest('head_el_[0-9]*_[0-9][0-9][0-9][0-9].json')
                    if not cal:
                        return self.send('no calibration yet')
                    # user, 25 Nov: no smoothing (--brg-avg 1; 5, then 3 lagged), elevation antenna every 2nd update
                    argv = ['head_app.py', 'fixed', '--cal', cal, '--switch-rx1', '17', '--switch-az', '24', '--el-ctrl', '0',
                            '--fc', '5819.5', '--tone', '0.5', '--gain', '56', '--osd', '', '--fast-cap', '--brg-avg', '1', '--el-every', '2'] + (['--el-cal', el] if el else [])
                    return self.send(start('fixed', argv))
                if a == 'run':
                    cal, peak = latest_cal()
                    if not cal:
                        return self.send('no calibration yet')
                    thr = float(q.get('thr') or max(12, (peak or 27) - 15))
                    argv = ['head_app.py', 'run', '--cal', cal, '--thr', str(thr)] + (['--no-imu'] if q.get('noimu') else [])
                    return self.send(start('search', argv))
            except (KeyError, ValueError) as e:
                return self.send(f'bad input: {html.escape(str(e))}')
        self.send_error(404)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8080)
    a = ap.parse_args()
    print(f'http://helmet.local:{a.port}', flush=True)
    ThreadingHTTPServer(('', a.port), H).serve_forever()


if __name__ == '__main__':
    main()
