"""Read-only, no-store, local box viewer of the current validated OSC9 stream."""
import http.client
import json
import struct
import sys
import time
import threading
import re
from math import isfinite
from local_gallery_v10 import Local,ThreadingHTTPServer,ROOT
sys.path.insert(0,str(ROOT/"software/host_pc"))
sys.path.extend([str(ROOT/"verification/sim_python"),str(ROOT/"verification/v9_verify")])
from workstation_depth_v9 import cv2,np
from geometry_v10 import box_face_v10 as bf
from geometry_v10.box_tracker_v10 import Tracker
from geometry_v10 import grounded_box_v10 as table_view
cv2.setNumThreads(1)
BASE="http://127.0.0.1:18611"
PORT=18612
HOME=ROOT/"software/host_pc/geometry_v10/box_live_v10.html"
HEADER=1024
EYE=320*240
SIZE=HEADER+2*EYE+160*214*2
MAX_AGE=420.
def parse_live(b,prev):
    if len(b)!=SIZE:return
    src=json.loads(b[:HEADER])
    if (type(src) is not dict or src.get("mode")!=3 or src.get("raw")!=0
        or src.get("pick") is not None or not 0<=src["ms"]<=300
        or not isinstance(src["tick"],str) or not re.fullmatch("[0-9]{1,20}",src["tick"])
        or int(src["tick"])>=1<<64 or not re.fullmatch("[A-F0-9]{8}",src["code"])
        or not re.fullmatch("[0-9]{2}:[0-9]{2}:[0-9]{2}",src["seen"])
        or src["uid"]==prev or not 1<=src["uid"]<10**16
        or any(type(src[k]) is not int or not (0<=src[k]<1<<bits)
               for k,bits in (("uid",54),("epoch",32),("seq",32)))
        or any(type(src[k]) is not bool for k in ("low","glare","dim","loc_error"))
        or not 0<=src["uptime"] or not isfinite(src["uptime"])
        or (src["rx"] is not None and not 0<=src["rx"]<120)):
        return
    eyes=b[HEADER:HEADER+2*EYE]
    a=np.frombuffer(eyes,"u1").reshape(2,240,320)
    g=np.frombuffer(b,"<u2",offset=HEADER+2*EYE).reshape(160,214)
    if int(g.max())>=6144:return
    return src,eyes,a,g

def read_live(uid):
    conn=http.client.HTTPConnection("127.0.0.1",18611,timeout=.6)
    try:
        conn.request("POST",f"/display/{uid}/3/0/999/999",
                    headers={"Origin":BASE,"Sec-Fetch-Site":"same-origin","X-OSC9":"v10"})
        r=conn.getresponse()
        if (r.status!=200 or r.getheader('Content-Type')!='application/octet-stream'
            or r.getheader('Content-Length')!=str(SIZE)
            or 'no-store' not in r.getheader('Cache-Control','')):return
        b=r.read(SIZE+1)
    finally:conn.close()
    return parse_live(b,uid)

def shared(feed,uid,inspect):
    """Get the newest certified stereo pair in process, retaining no raster history."""
    from live_portal_v10 import compact,paused,STALE
    state,obj=feed.poll(uid)
    if state!="frame" or obj is None or paused():return
    when,m,b=obj
    f=b[0]
    if (m["uid"]==uid or f["frame_id"]!=m["seq"] or m["epoch"]!=f["cfg_epoch"] or
            f["calib_id"]!=0 or m["tick"]!=str(f["certificate"]["tick"]) or
            m["code"]!=format(f["crc32"],"08X")):return
    payload,_=compact(b,3,0,999,999,m["low"])
    stamp=time.perf_counter()-when
    if not 0<=stamp<STALE:return
    header=json.dumps(dict(m,mode=3,raw=0,pick=None,ms=round(stamp*1000,2)),separators=(",",":")).encode("ascii")
    if len(header)>=HEADER:return
    r=parse_live(header.ljust(HEADER)+b"".join(payload),uid)
    if r is None:return
    if not inspect:return r,None
    # The original full-resolution, post-grid eyes and matching Q6 are
    # visible to the local solver only. No route can return these bytes.
    full=tuple(np.ascontiguousarray(f[k]) for k in ("left","right","disp_q","conf"))
    if any(x.shape!=(480,640) or x.dtype!=dt
           for x,dt in zip(full,("u1","u1","<u2","u1"))):return
    expected=np.where(b[1][::3,::3],full[2][::3,::3],0)
    if not np.array_equal(r[3],expected):return
    return r,full

class Session:
    """Only retain the last pose hypothesis and timing. Never buffer images."""
    def __init__(self,feed=None):
        self.feed=feed
        self.tracker=Tracker()
        self.last=None
        self.run=0
    def stop(self):
        self.tracker.reset()
        self.last=None
    def close(self):
        self.tracker.close()
    def frame(self,uid,scene=False,inspect=False):
        full=None
        if self.feed is None:
            if inspect:return
            r=read_live(uid)
        else:
            item=shared(self.feed,uid,inspect)
            r,full=item if item is not None else (None,None)
        if r is None:
            self.stop()
            return
        m,eyes,a,g=r
        start=time.perf_counter()
        if self.last is not None:
            old,t=self.last
            delta=(m["seq"]-old["seq"])&0xffffffff
            dt=(int(m["tick"])-int(old["tick"]))&0xffffffffffffffff
            if (m["epoch"]!=old["epoch"] or m["uptime"]<old["uptime"] or start-t>.8):
                self.stop()
            elif (m["uid"]<=old["uid"] or not 0<delta<1<<31 or not 0<dt<1<<63):
                self.tracker.reset()
                return
        if self.last is None:self.run+=1
        self.last=m,start
        face=None
        reason='low' if m["dim"] else 'clock' if m["loc_error"] else 'table'
        if reason=='table' and np.count_nonzero(g)>=480:
            face,reason=table_view.detect(g,*a,full=full)
        if reason=='table':
            face=self.tracker.predict(g,*a,m["epoch"],m["tick"],m["seq"])
            reason="face" if face else "search"
        else:
            self.tracker.reset()
        data={k:m[k] for k in ("uid","seq","epoch","code","tick","seen","rx","dim","low","glare","ms","loc_error")}
        data.update(metric=False,face=face,run=self.run,tracked=self.tracker.route=="tracked",
                    fit=round((time.perf_counter()-start)*1000,2))
        data.update(path=reason,inspect=inspect,precision=self.feed is not None,
                    preview=bool(scene),latency=m.get("commit"),sync=m.get("t"),
                    absent=m.get("absent"),invalid=m.get("invalid"),supported=m.get("supported"))
        if data["fit"]+data["ms"]>(4900. if inspect else MAX_AGE):
            self.stop()
            return
        return data,eyes+(g.tobytes() if scene and not(m["dim"] or m["loc_error"]) else bytes(g.nbytes) if scene else b"")

class Handler(Local):
    protocol_version="HTTP/1.1"
    def setup(self):
        self.request.settimeout(3.)
        super().setup()
    def do_GET(self):
        if not self.local():return self.reply(b"",code=403)
        if self.path=="/" and HOME.resolve()==HOME and HOME.is_file():
            return self.reply(HOME.read_bytes())
        if self.path=="/health":
            state,t=self.server.info
            age=time.perf_counter()-t if t else None
            if age is None or age>.80:state={"state":"waiting","metric":False}
            return self.reply(json.dumps(dict(state,age=round(age,2) if age is not None else None,
                kernel=self.server.kernel,protocol=3,precision=self.server.session.feed is not None)).encode(),"application/json")
        return self.reply(b"",code=404)
    def do_POST(self):
        match=re.fullmatch(r"/(object|scene|inspect)/([0-9]{1,16})",self.path)
        if (not self.local() or self.headers.get("Origin")!=f"http://127.0.0.1:{self.server.server_port}"
            or self.headers.get("X-OSC9")!="v10" or self.headers.get("Sec-Fetch-Site","same-origin")!="same-origin"
            or self.headers.get("Transfer-Encoding") or self.headers.get("Content-Length","0")!="0" or not match):
            self.close_connection=True
            return self.reply(b"",code=403)
        if not self.server.gate.acquire(False):return self.reply(b"",code=204)
        try:
            try:
                if match[1]=="inspect" and self.server.session.feed is None:return self.reply(b"",code=409)
                result=self.server.session.frame(int(match[2]),match[1]!="object",match[1]=="inspect")
                if result is None:
                    self.server.info=({},0)
                    return self.reply(b"",code=204)
                data,eyes=result
                j=json.dumps(data,ensure_ascii=True,allow_nan=False,separators=(",",":")).encode()
            except (OSError,TimeoutError,http.client.HTTPException,ValueError,KeyError,TypeError,
                    OverflowError,ArithmeticError,cv2.error,np.linalg.LinAlgError):
                self.server.session.stop()
                self.server.info=({},0)
                return self.reply(b"",code=204)
            f=data['face']
            diag={k:v for k,v in data.items() if k!="face"}
            diag["state"]="frame"
            diag["face"]={k:v for k,v in f.items() if k in ("span","n","disp","clipped","res","coverage",
                    "lengths","edges","upright","visible","steps")} if f else None
            diag["complete"]=bool(f and f.get("side") and f["side"]["back"])
            self.server.info=(diag,time.perf_counter())
            return self.reply(struct.pack("<I",len(j))+j+eyes,"application/octet-stream")
        finally:self.server.gate.release()

class Station(ThreadingHTTPServer):
    def __init__(self,*args,feed=None,**kw):
        self.kernel="local" if bf.native.attach() else "numpy"
        self.info=({},0)
        self.gate=threading.Lock()
        self.session=Session(feed)
        super().__init__(*args,**kw)
    def server_close(self):
        super().server_close()
        with self.gate:self.session.close()
    def handle_error(self,request,address):
        if isinstance(sys.exc_info()[1],(ConnectionError,TimeoutError)):return
        super().handle_error(request,address)

if __name__=="__main__":
    if sys.argv[1:]:raise SystemExit("The live viewer accepts no external geometry or image inputs.")
    with Station(("127.0.0.1",PORT),Handler) as server:
        print("http://127.0.0.1:%d/"%PORT,flush=True)
        server.serve_forever()
