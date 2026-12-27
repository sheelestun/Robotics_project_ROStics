#!/usr/bin/env python3
"""Override-redirect fullscreen traffic light window on laptop (bypasses WM), controlled via HTTP."""
import json
import os
import signal
import socket
import sys
import threading
import time
import tkinter as tk
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HOST = '0.0.0.0'
PORT = 18765

COLORS = {
    'red': ('#ee2020', 'КРАСНЫЙ — стой'),
    'yellow': ('#f0c800', 'ЖЁЛТЫЙ — стой'),
    'green': ('#00e628', 'ЗЕЛЁНЫЙ — можно ехать'),
    'off': ('#000000', ''),
}

state = {'color': 'red'}
lock = threading.Lock()
srv_ref = None
root_ref = None


def do_exit():
    os._exit(0)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, ctype='text/plain'):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == '/set':
            c = (parse_qs(u.query).get('c') or [''])[0]
            if c not in COLORS:
                self._send(400, b'unknown color')
                return
            with lock:
                prev = state['color']
                state['color'] = c
            print(f'TL_HTTP_SET {prev}->{c} unix={time.time():.3f}', flush=True)
            self._send(200, b'ok\n')
        elif u.path == '/state':
            with lock:
                c = state['color']
            self._send(200, json.dumps({'color': c}).encode('utf-8'), 'application/json')
        elif u.path == '/quit':
            self._send(200, b'bye\n')
            if root_ref is not None:
                root_ref.after(0, lambda: threading.Thread(target=do_exit, daemon=True).start())
        else:
            self._send(404, b'not found')


def main():
    global srv_ref, root_ref
    srv = ThreadingHTTPServer((HOST, PORT), Handler)
    srv_ref = srv
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    root = tk.Tk()
    root_ref = root
    root.overrideredirect(True)
    root.attributes('-topmost', True)
    sw = int(root.winfo_screenwidth())
    sh = int(root.winfo_screenheight())
    root.geometry(f'{sw}x{sh}+0+0')
    root.configure(bg='#000000')
    canvas = tk.Canvas(root, bg='#000000', highlightthickness=0, bd=0, width=sw, height=sh)
    canvas.place(x=0, y=0, width=sw, height=sh)
    root.update()

    drawn = {'key': None}

    def redraw():
        w = int(root.winfo_width())
        h = int(root.winfo_height())
        with lock:
            c = state['color']
        key = (w, h, c)
        if drawn['key'] == key:
            return
        drawn['key'] = key
        canvas.delete('all')
        canvas.configure(bg='#000000')
        hexcol, label = COLORS[c]
        r = int(min(w, h) * 0.33)
        cx = w // 2
        cy = int(h * 0.52)
        if c != 'off':
            canvas.create_oval(cx - r, cy - r, cx + r, cy + r, fill=hexcol, outline=hexcol, width=2)
        if label:
            canvas.create_text(cx, int(h * 0.06), text=label, fill='#777777', font=('Sans', 20, 'bold'))
        root.update_idletasks()

    def tick():
        redraw()
        root.after(15, tick)

    def on_sig(signum, frame):
        do_exit()

    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, on_sig)

    print(f'TL_OD_READY screen={sw}x{sh} canvas={root.winfo_width()}x{root.winfo_height()} pid={os.getpid()}', flush=True)
    root.after(15, tick)
    root.mainloop()


if __name__ == '__main__':
    main()
