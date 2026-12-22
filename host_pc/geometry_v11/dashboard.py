"""Loopback dashboard. Input is a live, physically bound receiver only."""
from collections import deque,Counter
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
import json, time, threading, struct, socket, traceback
from urllib.parse import urlsplit, parse_qs
from . import bench_monitor,measure,capture_guard,live_roi,face_native,recency,follow,consensus_shot,current_position
from .measure import np, cv2
from udp_contest_v9 import CLOCK

HERE=Path(__file__).resolve().parent
FRESH=.30
TTL={"fast":1.4,"rigid":7.5}
STATIC={"/":("index.html","text/html; charset=utf-8"),
        "/app.js":("app.js","text/javascript; charset=utf-8"),
        "/field.js":("field.js","text/javascript; charset=utf-8"),
        "/caliper.js":("caliper.js","text/javascript; charset=utf-8"),
        "/viewguide.js":("viewguide.js","text/javascript; charset=utf-8"),
        "/style.css":("style.css","text/css; charset=utf-8")}


def encode(v):
    return json.dumps(v,allow_nan=False,ensure_ascii=False,separators=(",",":")).encode()


def tag(f):
    return "%08x-%016x-%08x"%(f["frame_id"],f["certificate"]["tick"],f["crc32"])


def scene(f):
    # A change detector only. These values never replace a measured point.
    return (f["left"][2::5,2::5].astype(np.int16), f["right"][2::5,2::5].astype(np.int16),
            f["disp_q"][2::5,2::5].astype(np.int32),
            ((f["conf"][2::5,2::5]&0x12)==2))


def compatible(a,b,roi=None):
    # Check lighting and geometry on each image and inside the detector ROI.
    # IDs never cross even if a scene is static. No propagation of masks or XYZ.
    rows=[(slice(None),slice(None))]
    if roi is not None:
        u,v,w,h=map(int,roi)
        rows.append((slice(max(0,v//5),h//5+1),slice(max(0,u//5),w//5+1)))
    for where in rows:
        for k in [0,1]:
            delta=np.abs(a[k][where]-b[k][where])
            if not delta.size or np.mean(delta>20)>.09 or float(delta.mean())>11.:return False
        q,r=a[2][where],b[2][where]
        use=a[3][where]&b[3][where]&(q>0)&(r>0)&(q<6144)&(r<6144)
        shared=int(use.sum())
        if shared==0:return False
        if shared>=64 and np.mean((np.abs(q-r)>112)[use])>.24:return False
    return True


def eligible(shot,f,gen,now,view=None):
    if shot is None or not f:return False
    g,base,analysis,test=shot
    if g!=gen or base["generation"]!=f["generation"]:return False
    age=now-base["seconds"]
    if not -.002<=age<TTL[analysis["method"]] or now-f["seconds"]>=FRESH:return False
    if analysis["frame"]!=measure.identity(base):return False
    return (compatible(test,view if view is not None else scene(f),analysis.get("surface",{}).get("roi"))
            and recency.retain(base,f,analysis) and ("desk_revision" not in analysis or
                 bench_monitor.unchanged(base,f,analysis)))


def encode_shot(v,now):
    g,f,a,_=v
    return dict(a,age_ms=round(1000*(now-f["seconds"]),1),key=tag(f))


def info(geom,f,rate,hz,counts,now):
    r=measure.describe(f)
    c=f["certificate"]
    near=None
    if c["max_q"]:
        # At-pixel code and coordinates validated in the OSC9 terminal certificate.
        near=dict(z_mm=geom.cam["fx"]*geom.cam["baseline_mm"]/(c["max_q"]/64.-geom.cam["d_cx"]),
                  u=c["max_x"],v=c["max_y"],q6=c["max_q"])
    if geom.wire.epoch==98 and f["cfg_epoch"]==98:
        r=dict(r,confidence_layout="axes_r4_q6_v11")
    return dict(r,cam=measure.camera(geom),key=tag(f),sectors=c["sectors"],level=c["global_alert"],
                nearest=near,commit_ms=c["commit_ms"],loc_ok=c["loc_ok"],loc_error=c["loc_error"],
                fps=rate,sensor_window_hz=hz,counts=counts,age_ms=max(0.,now-f["seconds"])*1000,
                accuracy_verified=False)


class Pipeline:
    def __init__(self,rx,geom,methods=("fast","rigid"),*,compiled=False,trial=None,complement=False,pool=None):
        self.trial=trial
        self.rx=rx
        self.geom=geom
        self.compiled=bool(compiled and geom.wire.epoch in (93,94,95,96,97,98))
        if self.compiled and face_native.LIB is None:raise RuntimeError("surface kernel not loaded")
        self.complement=bool(complement and self.compiled)
        self.pool=pool
        if pool is not None and (not self.complement or pool.geom is not geom or not pool.free):
            raise ValueError("worker configuration")
        self.candidates=Counter()
        # Keep a bounded queue of exact-frame responses, including abstentions.
        self.exposures=deque(maxlen=4)
        self.latency=deque(maxlen=3600)
        self.follow=follow.Follow(self)
        self.pair=capture_guard.Adjacent(self)
        self.bench=capture_guard.Bench(self)
        self.stop=threading.Event()
        self.auto_desk=bench_monitor.Monitor(self)
        self.lock=threading.Lock()
        self.ready=threading.Condition(self.lock)
        self.last={}
        self.errors={}
        self.active={}
        self.n={k:0 for k in methods}
        self.started=time.perf_counter()
        self.threads=[threading.Thread(target=self.solve,args=(k,),daemon=True,name=k) for k in methods]
        self.threads.append(threading.Thread(target=self.follow.run,daemon=True,name="following"))
        self.threads.append(threading.Thread(target=self.maintain,daemon=True,name="receipts"))
        self.hz=0.
        self.n_out=0
        self.stat=deque(maxlen=60)
    def start(self):
        for t in self.threads:t.start()
        return self
    def close(self):
        self.stop.set()
        self.auto_desk.end()
        for t in self.threads:t.join(timeout=8)
        if self.trial:self.trial.collect([],closing=True)
    def maintain(self):
        # Always drain metadata, even if all tabs close.
        while not self.stop.wait(.05):
            self.pair.expire()
            self.bench.expire()
            self.auto_desk.state()
            rows,hz=self.rx.drain()
            if self.trial:self.trial.collect(rows)
            if rows:self.hz=hz
            if self.rx.closed:return
    def latest(self):
        gen,ring,rate,counts=self.rx.read(time.perf_counter())
        return gen,ring[-1] if ring and not self.rx.closed else None,rate,counts
    def review(self,gen,f,method):
        if method=="rigid":
            from . import same_exposure,table_native
            rev=self.auto_desk.state()["revision"]
            item=self.auto_desk.review(gen,f)
            if item is not None:return item
            if self.compiled and table_native.LIB is not None:
                item=same_exposure.review(f,self.geom)
            else:item=measure.solve(f,self.geom,"live_model")
            return dict(item,method="rigid",free_revision=rev)
        if method=="fast" and self.compiled:
            start=time.perf_counter()
            estimate=current_position.locate(f,self.geom,self.complement)
            return dict(estimate,method="fast",frame=measure.identity(f),accuracy_verified=False,
                        ms=1000.*(time.perf_counter()-start))
        if method=="fast" and self.geom.wire.epoch in (93,94,95,96,97,98):
            return dict(measure.solve(f,self.geom,"live_fast"),method="fast")
        return measure.solve(f,self.geom,method)
    def finished(self,method,gen,f,snap,result,slot=None):
        accelerated=self.compiled and method=="fast"
        result["host_ms"]=(time.perf_counter()-f["seconds"])*1000
        # Reject non-serializable, wrong-frame or non-finite predictions here.
        encode(result)
        cand=(gen,f,result,snap)
        g,cur,_,_=self.latest()
        good=eligible(cand,cur,g,time.perf_counter())
        if method=="rigid" and not self.auto_desk.accepts(result):good=False
        if self.trial:self.trial.solved(method,good,result,slot=slot)
        with self.lock:
            self.n[method]+=1
            if accelerated:
                self.candidates[result["reason"] if good else "stale"]+=1
                self.latency.append([result["ms"],result["host_ms"]])
            if self.active.get(method)==f["frame_id"]:self.active.pop(method,None)
            self.errors.pop(method,None)
            if good:self.last[method]=cand
            else:self.last.pop(method,None)
            if accelerated:
                if self.complement and g==gen and cur and f["generation"]==cur["generation"]:
                    self.exposures.append(cand)
                self.ready.notify_all()

    def pipelined(self):
        # Local slots work in parallel with one another, rigid fitting and
        # the web endpoint. Consume in capture order only. Never queue old work.
        pool=self.pool
        pending={}
        prev=None
        while not self.stop.is_set() or pending:
            try:
                if pool.ready():
                    key,result=pool.take()
                    gen,f,snap,t0=pending[key]
                    result["ms"]=(time.perf_counter()-t0)*1.e3
                    self.finished("fast",gen,f,snap,result,slot=key)
                    pending.pop(key)
                    continue
                if pool.free and not self.stop.is_set():
                    gen,f,_,_=self.latest()
                    if f is not None and time.perf_counter()-f["seconds"]<.12:
                        key=(gen,f["generation"],tag(f))
                        if key!=prev:
                            prev=key
                            if self.trial:self.trial.started_solve("fast",gen,f,slot=key)
                            with self.lock:self.active["fast"]=f["frame_id"]
                            pending[key]=(gen,f,scene(f),time.perf_counter())
                            pool.send(f,key)
                            continue
                if pool.busy:pool.ready(.001)
                else:self.stop.wait(.001)
            except Exception as exc:
                if self.trial:
                    for key in pending:self.trial.solved("fast",False,error=type(exc).__name__,slot=key)
                with self.ready:
                    self.errors["fast"]=type(exc).__name__
                    self.last.pop("fast",None)
                    self.exposures.clear()
                    self.active.pop("fast",None)
                    self.ready.notify_all()
                traceback.print_exc()
                # Do not silently swap algorithms or reuse an untrusted process.
                return

    def solve(self,method):
        if method=="fast" and self.pool is not None:return self.pipelined()
        accelerated=self.compiled and method=="fast"
        prev=None
        while not self.stop.is_set():
            if method=="rigid" and self.follow.active():
                with self.lock:self.last.pop(method,None)
                self.stop.wait(.02)
                continue
            gen,f,_,_=self.latest()
            if f is None or tag(f)==prev or time.perf_counter()-f["seconds"]>.12:
                self.stop.wait(.002 if accelerated else .015)
                continue
            prev=tag(f)
            try:
                if self.trial:self.trial.started_solve(method,gen,f)
                with self.lock:self.active[method]=f["frame_id"]
                snap=scene(f)
                result=self.review(gen,f,method)
                self.finished(method,gen,f,snap,result)
            except Exception as exc:
                if self.trial:self.trial.solved(method,False,error=type(exc).__name__)
                with self.lock:
                    self.errors[method]=type(exc).__name__
                    self.last.pop(method,None)
                    self.active.pop(method,None)
                traceback.print_exc()
                self.stop.wait(.5)
            if accelerated:continue
            if method=="rigid" and self.auto_desk.state()["phase"]=="on":
                self.stop.wait(.008)
                continue
            self.stop.wait((.010 if self.geom.wire.epoch in (93,94,95,96,97,98) else .065) if method=="fast" else .25)
    def get(self,after="",kind="live",poll=0.,aligned=False,*,carton_only=False):
        deadline=time.perf_counter()+poll
        while True:
            gen,ring,rate,counts=self.rx.read(time.perf_counter())
            f=ring[-1] if ring and not self.rx.closed else None
            now=time.perf_counter()
            # A decoder reset clears the ring before the next complete
            # exposure lands. Spend only the existing long-poll budget.
            # Never return an old image, hide a closed receiver, delay a
            # status/lock request, or revive the caller's previous frame.
            if (f is None and kind=="live" and after and not self.rx.closed and
                    not self.rx.failure and not self.stop.is_set() and now<deadline):
                self.stop.wait(min(.002,deadline-now))
                continue
            if f is None or now-f["seconds"]>=FRESH:
                return dict(live=False,counts=counts,failed=bool(self.rx.failure)),None
            if kind!="live" or tag(f)!=after:break
            if now>=deadline:return None,None
            self.stop.wait(.002)
        # This is presentation pacing only. No backpressure on the sensor.
        paced=bool(aligned and self.complement and "fast" in self.n and "fast" not in self.errors and
                   kind=="live" and poll>0 and not self.follow.active())
        if paced and after:
            # The next admitted frame may already have a result in flight.
            # Do not drop it simply because a later frame has arrived.
            for i,base in enumerate(ring[:-1]):
                if tag(base)!=after:continue
                nxt=ring[i+1]
                if (now-nxt["seconds"]<1.5/30. and f["generation"]==nxt["generation"] and
                        base["generation"]==nxt["generation"] and
                        (nxt["frame_id"]-base["frame_id"])&0xffffffff==1):
                    ring=ring[:i+2]
                    f=nxt
                break
        with self.ready:
            if aligned and self.compiled and kind=="live":
                # With independent area detection, cap waiting at two frame
                # periods from receipt. The original fast path stays unchanged.
                end=min(deadline,f["seconds"]+2./30. if paced else now+1./60.)
                def answered():
                    if paced and self.exposures and self.exposures[-1][1]["seconds"]>=f["seconds"]:
                        return True
                    latest=self.last.get("fast")
                    return (self.stop.is_set() or (latest is not None and
                            latest[1]["seconds"]>=f["seconds"]))
                self.ready.wait_for(answered,max(0.,end-now))
                now=time.perf_counter()
                if self.rx.closed or now-f["seconds"]>=FRESH:
                    return dict(live=False,counts=counts,failed=bool(self.rx.failure)),None
            cache=self.last.copy()
            if paced:
                exact=next((v for v in reversed(self.exposures) if v[0]==gen and v[1] is f),None)
                if exact:cache["fast"]=exact
            active=self.active.copy()
            errors=self.errors.copy()
            done=self.n.copy()
        if paced:
            current,latest,_,_=self.latest()
            if current!=gen or not latest or latest["generation"]!=f["generation"]:return None,None
        # A cold carton response replaces the two generic overlays. Avoid
        # comparing and serializing those caches on this path. Keep all
        # hardware measurements and the fixed-desk / follow paths intact.
        cold=bool(carton_only and kind=="live" and not self.auto_desk.engaged() and
                  not self.follow.active())
        if cold:cache={}
        view=scene(f) if cache else None
        use={}
        for k,v in cache.items():
            if v[1]["seconds"]>f["seconds"]:continue
            if (k!="rigid" or self.auto_desk.accepts(v[2])) and eligible(v,f,gen,now,view):use[k]=v
            else:
                with self.lock:
                    if self.last.get(k) is v:self.last.pop(k,None)
        if kind in TTL:
            if kind not in use:return dict(live=True,available=False),None
            # The payload and the model both come from the ORIGINAL frame.
            f=use[kind][1]
        meta=info(self.geom,f,rate,self.hz,counts,now)
        # Never transfer a screen-space annotation from a newer frame to
        # a locked model view, or draw a delayed model on a live frame.
        meta["hw_visible"]=bool(not cold and kind in ("live","status") and not meta["dim"] and live_roi.stable(ring))
        meta["exact_surface"]=bool(kind=="live" and meta["hw_visible"] and self.compiled and
            "fast" in use and use["fast"][2].get("plane") and
            use["fast"][2]["frame"]==meta["frame"] and use["fast"][1] is f)
        meta.update(live=True,available=True,source=kind,rx_generation=gen,compiled=self.compiled,done=done,active=active,errors=errors,
                    shots={k:encode_shot(v,now) for k,v in use.items() if kind in ("live","status") or k==kind})
        meta["exact_position"]=False if cold else current_position.exact(meta,use.get("fast"),f)
        meta["desk"]=self.auto_desk.state()
        if kind in ("live","status"):
            # A live request can wait up to its own budget for this exact
            # exposure. The receiver never blocks on the modelling thread.
            # Do not interleave unmeasured frames with measured ones during
            # a confirmed track. Lost state is always delivered immediately.
            wait=max(0.,min(deadline-time.perf_counter(),2./30.)) if kind=="live" else 0.
            state,current=self.follow.snapshot(f,wait)
            if state and kind=="live" and poll>0:
                if state["phase"]=="pending":return None,None
                g,newest,_,_=self.latest()
                if g!=gen or not newest or newest["generation"]!=f["generation"]:
                    return None,None
                meta["age_ms"]=max(0.,time.perf_counter()-f["seconds"])*1000.
            if state:
                meta["tracking"]=state
                meta["shots"].pop("rigid",None)
                if current:
                    meta["shots"]["track"]=dict(current,age_ms=(time.perf_counter()-f["seconds"])*1000)
            if time.perf_counter()-f["seconds"]>=FRESH or self.rx.closed:
                return dict(live=False,counts=counts,failed=bool(self.rx.failure)),None
        if kind=="status":return meta,None
        self.n_out+=1
        meta["age_ms"]=max(0.,time.perf_counter()-f["seconds"])*1000.
        return meta,f["raw"]


class Server(ThreadingHTTPServer):
    daemon_threads=True
    allow_reuse_address=False
    def __init__(self,pipe,port=18613):
        self.pipe=pipe
        self.command_gate=threading.Lock()
        self.carton_gate=threading.Lock()
        self.carton_result=None
        self.assets={k:((HERE/name).read_bytes(),mime) for k,(name,mime) in STATIC.items()}
        if getattr(pipe,"cartons",False):
            page,mime=self.assets["/"]
            self.assets["/"]=(page.replace(b"<body>",b'<body data-cartons="on">',1),mime)
        if port==0:
            # A Windows ephemeral range may include browser-blocked ports (e.g. 1723).
            # Bind directly, keeping exclusive access, without a probe/close race.
            from secrets import randbelow
            import errno
            for attempt in range(32):
                try:
                    super().__init__(("127.0.0.1",30000+randbelow(30000)),Handler)
                    break
                except OSError as exc:
                    if exc.errno not in (errno.EADDRINUSE,errno.EACCES) or attempt==31:raise
        else:
            super().__init__(("127.0.0.1",port),Handler)
        self.origin="http://127.0.0.1:"+str(self.server_port)
    def server_bind(self):
        if hasattr(socket,"SO_EXCLUSIVEADDRUSE"):self.socket.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
        super().server_bind()


class Handler(BaseHTTPRequestHandler):
    protocol_version="HTTP/1.1"
    def log_message(self,*args):pass
    def setup(self):
        self.request.settimeout(4)
        self.request.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        super().setup()
    def reply(self,code,mime,body=b"",extra=b""):
        self.send_response(code)
        if self.close_connection:self.send_header("Connection","close")
        self.send_header("Content-Type",mime)
        self.send_header("Content-Length",str(len(body)+len(extra)))
        self.send_header("Cache-Control","no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("Cross-Origin-Resource-Policy","same-origin")
        self.send_header("Content-Security-Policy",
            "default-src 'self'; style-src 'self'; base-uri 'none'; frame-ancestors 'none'; object-src 'none'")
        self.end_headers()
        if body:self.wfile.write(body)
        if extra:self.wfile.write(extra)
    def handle(self):
        try:super().handle()
        except (ConnectionResetError,ConnectionAbortedError,BrokenPipeError,TimeoutError):
            self.close_connection=True
    def do_POST(self):
        try:
            h=self.headers
            fixed=self.path in ("/empty","/parcel","/recheck","/forget")
            moving=self.path in ("/follow","/unfollow","/remeasure")
            auto=self.path in ("/desk_start","/desk_end")
            if (not fixed and not moving and not auto and self.path not in ("/front","/adjacent","/clear","/trial","/static8") or
                "http://"+h.get("Host","")!=self.server.origin or h.get("Origin")!=self.server.origin or
                h.get("Sec-Fetch-Site","same-origin")!="same-origin" or h.get("X-OmniStereo")!="osc9-v11"
                or "Transfer-Encoding" in h or h.get("Content-Length","0")!="0"):
                self.close_connection=True
                return self.reply(403,"text/plain")
            if not self.server.command_gate.acquire(blocking=False):
                return self.deliver(dict(ok=False,why="busy"),None)
            try:
                trial=getattr(self.server.pipe,"trial",None)
                if self.path=="/trial":
                    if trial is None:return self.reply(404,"text/plain")
                    return self.deliver(trial.begin(self.server.pipe,h.get("X-Observation","rigid")),None)
                if trial and trial.busy and self.path not in ("/unfollow","/forget","/clear"):
                    return self.deliver(dict(ok=False,why="field_trial"),None)
                monitor=getattr(self.server.pipe,"auto_desk",None)
                if auto:
                    if monitor is None or h.get("X-Observation",""):return self.reply(400,"text/plain")
                    return self.deliver(monitor.begin() if self.path=="/desk_start" else monitor.end(),None)
                if monitor and monitor.engaged() and self.path not in ("/clear","/forget","/unfollow"):
                    return self.deliver(dict(ok=False,why="desk_active"),None)
                if moving:
                    return self.deliver(self.server.pipe.follow.command(self.path[1:],h.get("X-Observation","")),None)
                if self.server.pipe.follow.active():
                    return self.deliver(dict(ok=False,why="following"),None)
                if self.path=="/static8":
                    methods=h.get_all("X-Observation",[])
                    if methods==["carton"]:
                        from . import parcel_shot
                        return self.deliver(*parcel_shot.take(self.server.pipe))
                    if methods and methods!=[""]:return self.reply(400,"text/plain")
                    return self.deliver(*consensus_shot.take(self.server.pipe))
                session=self.server.pipe.bench if fixed else self.server.pipe.pair
                meta,raw=session.take(self.path[1:],h.get("X-Observation",""))
                return self.deliver(meta,raw)
            finally:self.server.command_gate.release()
        except (ConnectionResetError,ConnectionAbortedError,BrokenPipeError,TimeoutError):
            self.close_connection=True
    def do_GET(self):
        try:self.dispatch()
        except (ConnectionResetError,ConnectionAbortedError,BrokenPipeError,TimeoutError):
            self.close_connection=True
    def dispatch(self):
        h=self.headers
        if ("http://"+h.get("Host","")!=self.server.origin or
            h.get("Origin",self.server.origin)!=self.server.origin or
            h.get("Sec-Fetch-Site","none") not in ("same-origin","none")):
            return self.reply(403,"text/plain")
        path=urlsplit(self.path)
        if path.path in self.server.assets:
            raw,mime=self.server.assets[path.path]
            return self.reply(200,mime,raw)
        if h.get("X-OmniStereo")!="osc9-v11":return self.reply(403,"text/plain")
        if path.path=="/trial":
            trial=getattr(self.server.pipe,"trial",None)
            return self.deliver(trial.read() if trial else dict(status="disabled"),None)
        if path.path not in ("/live","/fast","/rigid","/status"):return self.reply(404,"text/plain")
        query=parse_qs(path.query)
        kind=path.path[1:]
        if kind=="live" and query.get("carton")==["1"]:
            meta,raw=self.parcel_frame(query.get("after",[""])[0])
            return self.deliver(meta,raw)
        meta,raw=self.server.pipe.get(query.get("after",[""])[0],kind,.08 if kind=="live" else 0.,
                                       aligned=query.get("align")==["1"])
        return self.deliver(meta,raw)
    def parcel_frame(self,after):
        from . import carton_now
        pipe=self.server.pipe
        meta,raw=pipe.get(after,"live",.08,aligned=False,carton_only=True)
        if raw is None or meta.get("tracking") or (meta.get("desk") or {}).get("phase","off")!="off":
            return meta,raw
        received=time.perf_counter()
        frame=meta["frame"]
        solver=getattr(pipe,"parcel_solver",None)
        # Waiting for a new exposure must not prevent another viewer from
        # reading the current one. Only the numerical solve is serialized.
        signature=(meta["key"],meta["rx_generation"],frame.copy(),meta["cam"].copy(),meta["dim"],meta["loc_ok"],
                   meta["loc_error"],solver)
        trial=getattr(pipe,"trial",None)
        slot=None
        if not self.server.carton_gate.acquire(timeout=.09):return None,None
        try:
            start=time.perf_counter()
            if meta["age_ms"]+1000*(start-received)>=1000*FRESH:return None,None
            cached=self.server.carton_result
            shared=bool(cached and cached[0]==signature and 0.<=start-cached[1]<FRESH)
            if shared:
                _,_,v,elapsed=cached
            else:
                if trial and trial.busy:slot=trial.start_carton(pipe,meta,raw)
                try:v=solver(meta,raw) if solver else carton_now.analyze(meta,carton_now.decoded(raw))
                except Exception as exc:
                    if slot is not None:trial.solved("carton",False,error=type(exc).__name__,slot=slot)
                    raise
                elapsed=1000*(time.perf_counter()-start)
                self.server.carton_result=(signature,start,v,elapsed)
        finally:self.server.carton_gate.release()
        gen,cur,_,_=pipe.latest()
        age=meta["age_ms"]+1000*(time.perf_counter()-received)
        valid=(cur is not None and gen==meta["rx_generation"] and cur["generation"]==frame["generation"]
               and cur["calib_id"]==frame["cal"] and cur["cfg_epoch"]==frame["epoch"] and age<1000*FRESH
               and pipe.auto_desk.state()["revision"]==meta["desk"]["revision"] and not pipe.follow.active())
        item=dict(v,key=meta["key"],frame=frame,ms=elapsed,shared=shared,host_ms=age,age_ms=age,
                  accuracy_verified=False,inherited_dimensions=False)
        if slot is not None:trial.solved("carton",valid,item,slot=slot)
        if not valid:return None,None
        return dict(meta,age_ms=age,hw_visible=False,exact_surface=False,exact_position=False,
                    carton_static=solver is not None,shots=dict(carton=item)),raw

    def deliver(self,meta,raw):
        if meta is None:return self.reply(204,"text/plain")
        if raw is None:return self.reply(200,"application/json",encode(meta))
        if (meta.get("desk") or {}).get("phase","off")=="off":self.server.pipe.follow.offer(meta,raw)
        header=encode(meta)
        self.reply(200,"application/octet-stream",struct.pack("<I",len(header))+header,raw)
