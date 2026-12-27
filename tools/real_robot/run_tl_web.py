#!/usr/bin/env python3
"""Self-contained traffic light appliance: HTTP server + fullscreen Firefox kiosk."""
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HOST = '0.0.0.0'
PORT = 18765

COLORS = {
    'red': ('#f22020', 'КРАСНЫЙ — стой'),
    'yellow': ('#f5cc00', 'ЖЁЛТЫЙ — стой'),
    'green': ('#00e628', 'ЗЕЛЁНЫЙ — можно ехать'),
    'off': ('#000000', ''),
}

state = {'color': 'red'}
lock = threading.Lock()
stop_event = threading.Event()

HTML = """<!doctype html>
<html><head><meta charset="utf-8"><title>Traffic Light</title>
<style>
html,body{margin:0;padding:0;width:100%;height:100%;background:#000;overflow:hidden;cursor:none;user-select:none;}
#wrap{position:fixed;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center;}
#dot{width:72vmin;height:72vmin;border-radius:50%;background:#f22020;}
#lbl{margin-top:3vmin;color:#777;font:bold 28px sans-serif;min-height:34px;}
</style></head>
<body><div id="wrap"><div id="dot"></div><div id="lbl"></div></div>
<script>
const COL = {red:'#f22020', yellow:'#f5cc00', green:'#00e628', off:'#000000'};
const TXT = {red:'КРАСНЫЙ', yellow:'ЖЁЛТЫЙ', green:'ЗЕЛЁНЫЙ', off:''};
let last = '';
async function poll() {
  try {
    const r = await fetch('/state?t=' + Date.now(), {cache:'no-store'});
    const j = await r.json();
    if (j.color !== last && COL[j.color]) {
      document.getElementById('dot').style.background = COL[j.color];
      document.getElementById('lbl').textContent = TXT[j.color];
      last = j.color;
    }
  } catch(e) {}
}
setInterval(poll, 35);
poll();
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, ctype='text/plain'):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == '/':
            self._send(200, HTML.encode('utf-8'), 'text/html; charset=utf-8')
        elif u.path == '/set':
            c = (parse_qs(u.query).get('c') or [''])[0]
            if c not in COLORS:
                self._send(400, b'bad color')
                return
            with lock:
                prev = state['color']
                state['color'] = c
            print(f'TL_SET {prev}->{c} t={time.time():.3f}', flush=True)
            self._send(200, b'ok\n')
        elif u.path == '/state':
            with lock:
                c = state['color']
            body = json.dumps({'color': c, 't': time.time()}).encode('utf-8')
            self._send(200, body, 'application/json')
        elif u.path == '/quit':
            self._send(200, b'bye\n')
            stop_event.set()
        else:
            self._send(404, b'not found')


def main():
    prof = tempfile.mkdtemp(prefix='tl_ff_profile_')
    with open(os.path.join(prof, 'user.js'), 'w', encoding='utf-8') as uf:
        uf.write('''
user_pref("browser.shell.checkDefaultBrowser", false);
user_pref("browser.startup.homepage_override.mstone", "ignore");
user_pref("browser.aboutwelcome.enabled", false);
user_pref("datareporting.policy.dataSubmissionEnabled", false);
user_pref("browser.tabs.warnOnClose", false);
''')
    srv = ThreadingHTTPServer((HOST, PORT), Handler)
    srv.daemon_threads = True
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()

    ff_bin = shutil.which('firefox') or '/usr/bin/firefox'
    cmd = [ff_bin, '--no-remote', '--profile', prof, '--kiosk', '--new-instance',
           f'http://127.0.0.1:{PORT}/']
    env = dict(os.environ)
    # let Firefox pick Wayland or X11 as normal desktop session does
    proc = subprocess.Popen(cmd, stdout=open('/tmp/tl_ff.out', 'w'), stderr=subprocess.STDOUT,
                            stdin=subprocess.DEVNULL, env=env, start_new_session=True)
    print(f'TL_WEB_SERVER_UP port={PORT} firefox_pid={proc.pid}', flush=True)

    def on_sig(signum, frame):
        stop_event.set()

    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, on_sig)

    # monitor: exit if browser window is closed manually by user (so we notice immediately)
    while not stop_event.is_set():
        if proc.poll() is not None:
            print(f'FIREFOX_EXITED rc={proc.returncode}', flush=True)
            break
        time.sleep(0.2)

    try:
        import urllib.request
        # no-op
    except Exception:
        pass
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except Exception:
        pass
    try:
        proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except Exception:
            pass
    srv.shutdown()
    try:
        shutil.rmtree(prof, ignore_errors=True)
    except Exception:
        pass
    print('TL_WEB_STOPPED_CLEANLY', flush=True)
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
