"""Loopback framing service for operator capture only. No measurement workers or file capture."""
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlsplit,parse_qs
from hallway_capture import profile,sha,ACTIVE,RESULTS,time,stamp,require,m,json,cv2
from live_binding import current
from geometry_v11 import isolated_input


class Feed(BaseHTTPRequestHandler):
    protocol_version="HTTP/1.1"

    def handle(self):
        # Either view can be closed while this persistent local socket is idle.
        try:super().handle()
        except (ConnectionResetError,ConnectionAbortedError,BrokenPipeError):pass

    def log_message(self,*args):
        pass

    def do_GET(self):
        if (self.headers.get("Host")!="127.0.0.1:18613" or self.headers.get("Origin") or
            self.headers.get("X-OmniStereo")!="osc9-v11"):
            self.send_error(403)
            return
        uri=urlsplit(self.path)
        if uri.path not in ("/status","/live"):
            self.send_error(404)
            return
        prior=parse_qs(uri.query).get("after",[""])[0]
        end=time.perf_counter()+.3
        rx=self.server.rx
        while True:
            now=time.perf_counter()
            gen,ring,rate,_=rx.read(now)
            f=ring[-1] if ring and not rx.closed else None
            live=bool(f and -.003<=now-f["seconds"]<=.15)
            key="%08x-%016x-%08x"%(f["frame_id"],f["certificate"]["tick"],f["crc32"]) if live else ""
            if uri.path=="/status" or (live and prior!=key) or now>=end:break
            time.sleep(.003)
        if uri.path=="/status":
            packet=json.dumps(dict(live=live,frames=rx.dec.validated,mode="framing",fps=rate,
                 failure=bool(rx.failure)),allow_nan=False).encode("ascii")
            mime="application/json"
        elif live and prior!=key:
            self.server.geom.check(f)
            meta=dict(m.describe(f),source="live",available=True,live=True,key=key,cam=m.camera(self.server.geom),
                      rx_generation=gen,age_ms=max(0.,(now-f["seconds"])*1.e3))
            raw=json.dumps(meta,allow_nan=False).encode("utf8")
            packet=len(raw).to_bytes(4,"little")+raw+f["raw"]
            mime="application/octet-stream"
        else:
            packet=b""
            mime="application/octet-stream"
        self.send_response(200 if packet else 204)
        self.send_header("Content-Type",mime)
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Length",str(len(packet)))
        self.end_headers()
        if packet:self.wfile.write(packet)


def main():
    cv2.setNumThreads(1)
    sig=sha(ACTIVE)
    profile()
    _,geom,grid=current()
    require(sha(ACTIVE)==sig,"binding changed")
    dest=RESULTS/("framing_"+stamp())
    dest.mkdir()
    print(dest.name,flush=True)
    with isolated_input.live(geom,grid) as rx,ThreadingHTTPServer(("127.0.0.1",18613),Feed) as server:
        server.rx=rx
        server.geom=geom
        server.timeout=.15
        while not rx.closed and not (dest/"stop").exists():
            server.handle_request()
        print("received",rx.dec.validated,"failed",bool(rx.failure),flush=True)

if __name__=="__main__":main()
