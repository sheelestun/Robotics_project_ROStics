"""Loopback-only bridge to the fixed NetBird peer, without system HTTP proxies."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from http.client import HTTPConnection, HTTPException
import re

class Panel(BaseHTTPRequestHandler):
    def forward(self):
        if self.headers.get('Host') != '127.0.0.1:8765':
            return self.send_error(403)
        if self.path != '/' and self.headers.get('Sec-Fetch-Site') == 'cross-site':
            return self.send_error(403)
        headers = {}
        if self.command == 'POST':
            if (self.path not in ('/start','/stop','/pulse')
                    or self.headers.get('Origin') != 'http://127.0.0.1:8765'
                    or self.headers.get('X-Operator') != 'panel'
                    or self.headers.get('Content-Length','0')!='0' or 'Transfer-Encoding' in self.headers):
                return self.send_error(403)
            headers={'Origin':'http://100.107.245.65:8765','X-Operator':'panel','X-Run':self.headers.get('X-Run','')}
        elif self.path not in ('/','/camera','/overlay','/masks','/state','/history') and not re.fullmatch(r'/archive/track_(?:full|web_run_)[\w-]+/f_[0-9.]+\.jpg', self.path):
            return self.send_error(404)
        if self.command=="GET" and "gzip" in self.headers.get("Accept-Encoding",""):headers["Accept-Encoding"]="gzip"
        conn=HTTPConnection('100.107.245.65',8765,timeout=8)
        try:
            conn.request(self.command,self.path,headers=headers)
            r=conn.getresponse()
            data=r.read()
        except (OSError,HTTPException):
            return self.send_error(502,'Robot unavailable over NetBird')
        finally:
            conn.close()
        self.send_response(r.status)
        if r.getheader("Content-Encoding")=="gzip":self.send_header("Content-Encoding","gzip")
        self.send_header('Content-Type',r.getheader('Content-Type','application/octet-stream'))
        self.send_header('Content-Length',str(len(data)))
        self.send_header('X-Frame-Options','DENY')
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        self.wfile.write(data)

    do_GET=do_POST=forward

    def log_message(self,*args):
        pass

if __name__=='__main__':
    ThreadingHTTPServer(('127.0.0.1',8765),Panel).serve_forever()
