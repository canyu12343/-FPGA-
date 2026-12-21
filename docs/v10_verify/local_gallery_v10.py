"""Local-only, allowlisted view of the unchanged, synthetic RTL results."""
import re
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
DATA=ROOT/"board_test_kit/results_v10/rtl_gallery_20261221_153602_130876"
class Local(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def local(self):
        return self.headers.get("Host")==("127.0.0.1:%d"%self.server.server_port) and self.client_address[0]=="127.0.0.1"
    def reply(self,data,kind="text/html; charset=utf-8",code=200):
        self.send_response(code)
        if self.close_connection:self.send_header("Connection","close")
        self.send_header("Cache-Control","private, no-store, max-age=0")
        self.send_header("Cross-Origin-Resource-Policy","same-origin")
        self.send_header("Referrer-Policy","no-referrer")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("X-Frame-Options","DENY")
        self.send_header("Content-Type",kind)
        self.send_header("Content-Length",str(len(data)))
        self.end_headers()
        try:self.wfile.write(data)
        except ConnectionError:pass
    def do_GET(self):
        if not self.local():return self.reply(b"",code=403)
        if self.path in ("/","/index.html"):p=DATA/"index.html"
        elif re.fullmatch(r"/f_(?:0[1-9]|[1-7][0-9]|80)/view\.html",self.path):p=DATA/self.path[1:]
        else:return self.reply(b"",code=404)
        if p.resolve()!=p or not p.is_file():return self.reply(b"",code=404)
        s=p.read_text(encoding="utf-8")
        if p.name=="view.html":
            n=int(p.parent.name[2:])
            def link(i,t):
                return f'<a style="color:#056659;text-decoration:none" href="/f_{i:02d}/view.html">{t}</a>'
            nav='<div style="font-size:14px;display:flex;flex-wrap:wrap;gap:20px;align-items:center;padding:5px 0 11px;color:#42616a"><a style="color:#056659" href="/">全部 80 例</a>'+link((n-2)%80+1,'上一例')+f'<strong>案例 {n:02d}　·　720p 合成双目输入　/　Verilator 离线开发集</strong>'+link(n%80+1,'下一例')+'</div>'
            s=s.replace("<main>","<main>"+nav,1)
        self.reply(s.encode("utf-8"))

if __name__=="__main__":
    http=ThreadingHTTPServer(("127.0.0.1",18610),Local)
    print("http://127.0.0.1:18610/f_08/view.html",flush=True)
    http.serve_forever()
