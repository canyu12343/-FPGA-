"""VGA OSC9 viewer for the local desktop. Single receiver, no image storage.
The HTML app consumes only the newest frame. Closing/hiding it releases UDP.
No reprogramming, camera, host, COM or network settings are exposed over HTTP.
"""
from local_gallery_v10 import Local,ThreadingHTTPServer,ROOT,Path
from optical_station_v10 import (current,profile,row_input,threading,socket,time,sys,SOURCE,need,
       json,np,cv2,verified_policy,identity,STALE,panel,deque)
from active_receiver_v10 import ACTIVE
from udp_contest_v9 import DTYPE,reliable
from datetime import datetime
import re
PORT=18611
HOME=ROOT/"software/host_pc/geometry_v10/live_portal_v10.html"
PAUSE=ROOT/".sim_out/v10/portal.pause"
ORIGIN=f"http://127.0.0.1:{PORT}"
clock=time.perf_counter
SHAPE=(480,640)
N=480*640
HEADER=1024
def validate():
    p=current()
    verified_policy()
    cfg,grid,m=profile(p["run"])
    need(cfg.epoch==p["epoch"] and m["grid"]==p["grid"] and p["metric"] is False,"profile")
    need(DTYPE.descr==[(k,"|u1") for k in ("raw_left","raw_right","left","right")]+[("disp_q","<u2"),("conf","|u1")],"layout")
    return p,row_input.RowInput(cfg,grid,m["grid"])
def paused():return PAUSE.exists()
# Only an 8-bit display index is transferred to the colour layer. Exact Q6,
# confidence and support for a chosen coordinate come from this SAME frame.
RAMP=np.zeros(65536,np.uint8)
RAMP[1:6144]=1+np.rint(254*np.sqrt(np.arange(1,6144)/6144.)).astype("u1")
SHADE=(np.arange(256)*.75).astype("u1")
def compact(b,mode,raw,x,y,low):
    f,mask,boostL,boostR=b
    q,c=f["disp_q"],f["conf"]
    def thumbnail(g):
        return cv2.resize(np.ascontiguousarray(g),(320,240),interpolation=cv2.INTER_AREA).tobytes()
    left,right=(f["raw_left"],f["raw_right"]) if raw else (boostL,boostR)
    eyes=(thumbnail(left),thumbnail(right))
    sample=None
    if 0<=x<640 and 0<=y<480:
        sample=(x,y,int(q[y,x]),int(c[y,x]),bool(mask[y,x]))
    if mode==3:
        # A sparse, exact oriented u/v/disparity plot. Never convert to mm.
        row=np.where(mask[::3,::3],q[::3,::3],np.uint16(0))
        return (*eyes,row.astype("<u2",copy=False).tobytes()),sample
    if mode==2:return (*eyes,boostL.tobytes()),sample
    idx=RAMP[q]
    if mode==1:return (*eyes,idx.tobytes()),sample
    plane=boostL.copy() if low else cv2.LUT(boostL,SHADE)
    cv2.copyTo(idx,mask.view("u1"),plane)
    return (*eyes,plane.tobytes(),np.packbits(mask,bitorder="little").tobytes()),sample

class Portal:
    def __init__(self):
        self.touch=-1.e9
        self.cv=threading.Condition()
        self.newest=None
        self.status="idle"
        self.uid=0
        self.active=False
        self.draws=0
        self.transmitted=0
        self.late=0
    def set_state(self,state,release=True):
        with self.cv:
            self.status=state
            if release:self.newest=None
            self.cv.notify_all()
    def poll(self,last):
        with self.cv:
            self.touch=clock()
            self.cv.notify_all()
            self.cv.wait_for(lambda:(self.newest is not None and self.uid!=last)
                   or self.status in ("busy","paused","error","invalid"),timeout=.18)
            obj=self.newest
            if paused():return "paused",None
            if obj is not None and self.uid!=last and 0<=clock()-obj[0]<STALE:return "frame",obj
            return ("wait" if self.status=="frame" else self.status),None
    def stream(self):
        while True:
            with self.cv:
                if clock()-self.touch>2.0:
                    self.newest=None
                    self.status="idle"
                    self.cv.wait_for(lambda:clock()-self.touch<2)
            if paused():
                self.set_state("paused")
                time.sleep(.20)
                continue
            self.set_state("check")
            try:self.session()
            except Exception as e:
                print(datetime.now().isoformat(timespec="seconds"),"input unavailable",type(e).__name__,str(e)[:130],flush=True)
                self.set_state("busy" if getattr(e,"winerror",None) in (10013,10048) else "error")
                time.sleep(2)
            finally:self.active=False
    def session(self):
        token=ACTIVE.read_bytes()
        p,rx=validate()
        need(ACTIVE.read_bytes()==token,"selection changed")
        if paused() or clock()-self.touch>2.:return
        stop=threading.Event()
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            if hasattr(socket,"SO_EXCLUSIVEADDRUSE"):sock.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
            sock.settimeout(.045)
            sock.bind(("",SOURCE[1]))
            self.active=True
            self.set_state("listening")
            worker=threading.Thread(target=rx.run,args=(sock,stop),daemon=True)
            worker.start()
            try:self.frames(rx,p,token)
            finally:
                stop.set()
                worker.join(timeout=2)
                self.set_state("paused" if paused() else "idle")
                print(datetime.now().isoformat(timespec="seconds"),"released",rx.dec.validated,dict(rx.dec.counts),flush=True)
                need(not worker.is_alive(),"reader did not exit")
    def frames(self,rx,p,token):
        last=None
        begun=clock()
        guard=begun
        dates=deque()
        low=False
        count=0
        first=before=None
        absent=0
        while clock()-self.touch<=2.:
            now=clock()
            if now>=guard:
                if paused() or ACTIVE.read_bytes()!=token:return
                guard=now+.10
            need(not rx.closed,rx.failure or "reader")
            rows,_=rx.drain()
            count+=len(rows)
            for z in rows:
                if first is None:first=z["seconds"]
                if before is not None:
                    gap=(z["frame_id"]-before)&0xffffffff
                    if 1<gap<100000:absent+=gap-1
                before=z["frame_id"]
            dates.extend(z["seconds"] for z in rows)
            _,batch,_,counts=rx.read(now)
            if not batch or identity(batch[-1])==last:
                if not batch and self.newest is not None:self.set_state("listening")
                time.sleep(.002)
                continue
            f=batch[-1]
            last=identity(f)
            need((f["width"],f["height"],f["calib_id"],f["cfg_epoch"],f["frac"],f["flags"])==
                 (640,480,0,p["epoch"],6,13) and len(f["raw"])==7*N,"frame")
            l,r,q,c=(np.ascontiguousarray(f[k]) for k in ("left","right","disp_q","conf"))
            mask=panel.cells.select(panel.cells.observe(l,r,q,c))
            need(not np.any(mask & ~reliable(q,c)),"uncorroborated")
            low,dim,glare,av,bv=panel.check_signal(f["raw_left"],f["raw_right"],low)
            cert=f["certificate"]
            while dates and dates[0]<now-3.:dates.popleft()
            rate=(len(dates)-1)/(dates[-1]-dates[0]) if len(dates)>=5 and dates[-1]>dates[0] else None
            m=dict(uid=self.uid+1,seq=f["frame_id"],epoch=p["epoch"],t=round(cert["skew_lines"],4),
                   dt=cert["dt_cyc"],rx=round(rate,2) if rate is not None else None,got=count,
                   incomplete=counts.get("incomplete",0),missing=counts.get("missing",0),crc=counts.get("crc",0),
                   absent=absent,uptime=round(now-begun,2),
                   L=round(av,1),R=round(bv,1),low=low,dim=dim,glare=glare,loc_error=bool(cert["loc_error"]),
                   supported=round(np.count_nonzero(mask)*100/N,2),invalid=round(int(cert["invalid"])*100/N,2),
                   refined=round(np.count_nonzero(c&128)*100/N,2),commit=round(cert["commit_ms"],2),
                   code=f'{f["crc32"]:08X}',tick=str(cert["tick"]),seen=datetime.now().strftime("%H:%M:%S"))
            # The panel tone curve is for the two displayed rectified eyes only.
            # Q6, confidence, left and right input bytes remain as decoded.
            payload=(f,mask,panel.render_eye(l,True,low),panel.render_eye(r,True,low))
            when=f["seconds"]
            if not 0<=clock()-when<STALE:continue
            with self.cv:
                self.uid=m["uid"]
                self.newest=(when,m,payload)
                self.status="frame"
                self.cv.notify_all()
    def info(self):
        with self.cv:
            obj=self.newest
            age=None if obj is None else round(1000*(clock()-obj[0]),1)
            return dict(state=self.status,udp=self.active,age_ms=age,draws=self.draws,bytes=self.transmitted,late=self.late,
                        last=obj[1] if age is not None and 0<=age<STALE*1000 else None)
class Viewer(Local):
    protocol_version="HTTP/1.1"
    def setup(self):
        self.request.settimeout(4.)
        super().setup()
    def log_error(self,*args):pass
    def do_GET(self):
        if not self.local():return self.reply(b"",code=403)
        if self.path=="/" and HOME.resolve()==HOME and HOME.is_file():return self.reply(HOME.read_bytes())
        if self.path=="/health":
            return self.reply(json.dumps(self.server.feed.info()).encode(),"application/json")
        return self.reply(b"",code=404)
    def do_POST(self):
        match=re.fullmatch(r"/display/([0-9]{1,16})/([0-3])/([01])/([0-9]{1,3})/([0-9]{1,3})",self.path)
        if (not self.local() or self.headers.get("Origin")!=ORIGIN or self.headers.get("X-OSC9")!="v10"
               or self.headers.get("Sec-Fetch-Site","same-origin")!="same-origin"
               or self.headers.get("Transfer-Encoding") or self.headers.get("Content-Length","0")!="0"
               or not match):
            self.close_connection=True
            return self.reply(b"",code=403)
        last,mode,raw,x,y=map(int,match.groups())
        if (x,y)!=(999,999) and (x>=640 or y>=480):return self.reply(b"",code=400)
        state,obj=self.server.feed.poll(last)
        if obj is None:return self.reply(json.dumps(dict(state=state)).encode(),"application/json")
        stamp,meta,b=obj
        payload,sample=compact(b,mode,raw,x,y,meta["low"])
        age=clock()-stamp
        if not 0<=age<STALE or paused():
            self.server.feed.late+=1
            return self.reply(b'{"state":"wait"}',"application/json")
        tag=json.dumps(dict(meta,mode=mode,raw=raw,pick=sample,ms=round(age*1000,2)),separators=(",",":")).encode("ascii")
        if len(tag)>=HEADER:return self.reply(b"",code=500)
        self.send_response(200)
        self.send_header("Content-Type","application/octet-stream")
        self.send_header("Cache-Control","no-store, private, max-age=0")
        self.send_header("Cross-Origin-Resource-Policy","same-origin")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("Content-Length",str(HEADER+sum(map(len,payload))))
        self.end_headers()
        try:
            self.wfile.write(tag.ljust(HEADER))
            for part in payload:self.wfile.write(part)
            self.server.feed.draws+=1
            self.server.feed.transmitted+=HEADER+sum(map(len,payload))
        except (ConnectionError,TimeoutError):self.close_connection=True
class Server(ThreadingHTTPServer):
    def handle_error(self,request,client_address):
        if isinstance(sys.exc_info()[1],(ConnectionError,TimeoutError)):return
        super().handle_error(request,client_address)
if __name__=="__main__":
    cv2.setNumThreads(1)
    if sys.argv[1:]==["--check"]:
        print("profile OK", validate()[0]["epoch"])
    elif not sys.argv[1:]:
        srv=Server(("127.0.0.1",PORT),Viewer)
        srv.feed=Portal()
        threading.Thread(target=srv.feed.stream,daemon=True).start()
        print(ORIGIN,flush=True)
        srv.serve_forever()
    else:raise SystemExit("Use --check or no arguments")
