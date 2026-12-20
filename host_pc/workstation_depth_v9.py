"""OSV9 FPGA depth. Only a fixed UDP peer. No capture-file or CPU disparity fallback.
Default ID zero is an uncalibrated, non-metric laboratory preview.
"""
import argparse,hashlib,json,os,socket,sys,threading,time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
for key in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMBA_NUM_THREADS","OMP_NUM_THREADS"):os.environ[key]="1"
from workstation_osv8_v9 import (Calibration,text,point_image,cloud,W,H,cv2,np,BORDER,AQUA,ORANGE)
from udp_depth_v9 import Decoder,Profile,SOURCE
from temporal_v7 import fuse_depth,measurement_gate
from calibration_pack_v9 import build,need,digest,KIT
MAIN="PG200  |  FPGA depth  |  OSV9"
VIEW="PG200  |  Hardware sample inspection"
STALE=.30


def palette():
    values=np.arange(6144,dtype=np.uint16)
    level=np.where(values<1024,values>>3,np.where(values<3072,96+(values>>5),144+(values>>6)))
    colors=np.zeros((65536,3),np.uint8)
    colors[1:6144]=cv2.applyColorMap(level[1:].astype("u1"),cv2.COLORMAP_TURBO)[:,0]
    colors.setflags(write=False)
    return colors


COLORS=palette()


class ProfileLock:
    def __init__(self,profile_path,source,audit):
        from verify_dataset_integrity import audit_captures
        self.path=profile_path.resolve(strict=True)
        self.source=source.resolve(strict=True)
        self.audit=audit.resolve(strict=True)
        need(self.source.parent.parent==(KIT/"captures").resolve() and
             self.source.parent.name.startswith("calib_") and self.source.name=="calib_640x480.json",
             "missing_original_vga_calibration")
        self.signature=[digest(p) for p in (self.path,self.source,self.audit)]
        cfg=json.loads(self.path.read_text(encoding="utf-8-sig"))
        cal=Calibration(self.source)
        need(cfg.get("mode")=="physical" and cfg.get("wire_id") and cfg["source_sha256"]==cal.digest
             and cfg["swap"] is cal.swap and self.signature[2]==cfg["audit_sha256"],"wrong_optical_profile")
        expect=self.source.parent.name
        need(any(("`"+expect+"`") in s and "**PASS**" in s for s in self.audit.read_text(encoding="utf-8-sig").splitlines()),
             "audit_failure")
        records,_=audit_captures(KIT/"captures",dev_only=True)
        need(any(r["dir"]==expect and (r["calib"] or {}).get("verdict")=="PASS" for r in records),"audit_changed")
        nodes,m,cam=build(json.loads(self.source.read_text(encoding="utf-8-sig")),
                          epoch=cfg["epoch"],buf_rows=cfg["params"]["BUF_ROWS"])
        tag=hashlib.sha256((m["calibration_sha256"]+":"+str(int(cal.swap))+":"+cal.digest).encode()).hexdigest()
        ident=int(tag[:8],16)
        need(ident not in (0,0x09000001) and cfg["profile_sha256"]==tag and
             cfg["internal_id"]==cfg["wire_id"]==ident and cfg["grid_crc32"]==m["grid_crc32"] and
             cfg["payload_sha256"]==hashlib.sha256(nodes.tobytes()).hexdigest() and
             cfg["params"]==m["hardware_params"] and cfg["camera"]==dict(cam,calib_id=ident),
             "calibration_id_or_grid_mismatch")
        self.profile=Profile(W,H,ident,cfg["epoch"],cal.swap)
        self.cam=cal.cam
        self.check()

    def check(self):
        need(self.signature==[digest(p) for p in (self.path,self.source,self.audit)],"restart_after_profile_change")


class Rx:
    """One socket reader. Publish immutable snapshots only on full frame/invalidity."""
    def __init__(self,profile):
        self.dec=Decoder(profile,timeout=.145)
        self.lock=threading.Lock()
        self.ring=deque(maxlen=8)
        self.gen=0
        self.closed=False
        self.times=deque(maxlen=60)
        self.failure=""

    def ingest(self,data,peer,now):
        old=self.dec.generation
        if data is None:
            self.dec.expire(now)
            frame=None
        else:frame=self.dec.push(data,peer,now)
        if frame is None and old==self.dec.generation:return
        with self.lock:
            if self.closed:return
            if old!=self.dec.generation or (frame and self.ring and
                    not 0<frame["seconds"]-self.ring[-1]["seconds"]<STALE):
                self.gen+=1
                self.ring.clear()
                self.times.clear()
            if frame:
                self.ring.append(frame)
                self.times.append(frame["seconds"])

    def read(self,now):
        with self.lock:
            # The read timestamp can predate an arrival between the UI's clock
            # read and acquisition of the lock. Never erase that newer frame.
            if self.ring and now-self.ring[-1]["seconds"]>=STALE:
                self.ring.clear()
                self.times.clear()
                self.gen+=1
            fresh=bool(self.ring)
            fps=(len(self.times)-1)/(self.times[-1]-self.times[0]) if fresh and len(self.times)>1 else 0
            return self.gen,tuple(self.ring) if fresh else (),fps,dict(self.dec.counts)

    def run(self,sock,stop):
        try:
            while not stop.is_set():
                try:
                    buf,addr=sock.recvfrom(2048)
                    self.ingest(buf,addr,time.perf_counter())
                except socket.timeout:self.ingest(None,None,time.perf_counter())
        except Exception as e:self.failure=str(e) or type(e).__name__
        finally:
            with self.lock:
                self.gen+=1
                self.ring.clear()
                self.closed=True


def snapshot(frames,cal):
    """Pure geometry only. Pixels are already rectified in FPGA hardware."""
    start=time.perf_counter()
    need(cal is not None and cal.profile.calib_id,"calibrated_firmware_required")
    cal.check()
    need(len(frames) in (1,8),"need_one_or_eight_complete_frames")
    p=cal.profile
    for i,f in enumerate(frames):
        need((f["width"],f["height"],f["calib_id"],f["cfg_epoch"],f["flags"],f["frac"])==
             (W,H,p.calib_id,p.epoch,p.flags|1,6) and abs(f["dline"])<=2,"camera_id_or_sync")
        if i:
            prior=frames[i-1]
            need(f["generation"]==prior["generation"] and ((f["frame_id"]-prior["frame_id"])&0xffffffff)==1 and
                 0<f["seconds"]-prior["seconds"]<.090,"frame_gap")
    f=frames[-1]
    q,conf=f["disp_q"],f["conf"]
    l,r=f["left"],f["right"]
    motion=None
    verdict=dict(reject="single_frame_cloud_only")
    if len(frames)==8:
        from metrology_v9 import measure_box_v9
        imgs=np.asarray([(x["left"],x["right"]) for x in frames])
        depth=np.stack([np.where((x["conf"]&0x12)==2,x["disp_q"],65535).astype("<u2") for x in frames])
        pair,motion,q=fuse_depth(imgs,depth,return_pair=True)
        l,r=pair
        conf=np.where(q==65535,0,f["conf"]).astype("u1")
        out=measure_box_v9(l,r,q,conf_u8=conf,**cal.cam)
        gate=measurement_gate(out,q.shape)
        if gate.get("valid") and out.get("publishable"):
            dims=[float(out[x]) for x in ("L_mm","W_mm","H_mm")]
            need(np.isfinite(dims).all() and min(dims)>0,"invalid_dimensions")
            verdict=dict(diagnostic_mm=dims)
        else:verdict=dict(reject=gate.get("reject_reason") or "solver_veto")
    pts,gray,cov=cloud(q,conf,l,cal.cam)
    cal.check()
    return dict(source="OSV9",fpga_depth=True,calibration=cal.signature[1],calib_id=p.calib_id,
        first=frames[0]["frame_id"],last=f["frame_id"],pairs=len(frames),raw_coverage=cov,
        motion=motion,seconds=time.perf_counter()-start,measurement_verified=False,**verdict),pts,gray


def render(profile,frames,fps,counts,right,status):
    im=np.empty((632,1280,3),np.uint8)
    if frames:
        cv2.rectangle(im,(0,0),(1279,56),BORDER,-1)
        cv2.rectangle(im,(0,537),(1279,631),BORDER,-1)
    else:cv2.rectangle(im,(0,0),(1279,631),BORDER,-1)
    text(im,"PG200    /    FPGA DEPTH",22,37,.82,AQUA,2)
    text(im,"OSV9    640 x 480    D96    Q6    ZNCC11",410,36,.65)
    text(im,"%.1f fps"%fps if frames else "OFFLINE",1090,38,.78,AQUA if frames else ORANGE,2)
    if frames:
        f=frames[-1]
        cv2.cvtColor(f["left"],cv2.COLOR_GRAY2BGR,dst=im[57:537,:W])
        if right:
            cv2.cvtColor(f["right"],cv2.COLOR_GRAY2BGR,dst=im[57:537,W:])
            label="RIGHT"
        else:
            # Fixed display transfer. Depth and confidence bytes are not altered.
            np.take(COLORS,f["disp_q"],axis=0,out=im[57:537,W:],mode="clip")
            label="Q6  /  DISPARITY"
        for x,s in ((0,"LEFT"),(W,label)):
            cv2.rectangle(im,(x+12,70),(x+208,102),BORDER,-1)
            text(im,s,x+25,93,.60)
        text(im,f"#{f['frame_id']}    dline {f['dline']:+d}    burst {len(frames)}/8    gaps {counts.get('missing',0)}    crc {counts.get('crc',0)}",20,570,.59)
    else:
        text(im,"NO FRESH VERIFIED FRAME",39,275,.95,ORANGE,2)
        text(im,"Check the dedicated gigabit port, camera lock and optical profile.",39,319,.69)
    label=f"CAL   {profile.calib_id:08X}    /    LAB ONLY" if profile.calib_id else "IDENTITY GRID    /    NO METRIC SCALE"
    text(im,label,817,570,.60,AQUA if profile.calib_id else ORANGE)
    text(im,status[:59],20,610,.55,ORANGE)
    text(im,"R   right     M   cloud     F   static 8     A / D   orbit     Q   exit",636,610,.53)
    return im


def run(profile,cal,seconds=0,headless=False):
    rx=Rx(profile)
    stop=threading.Event()
    status="Awaiting matching camera stream"
    if headless:need(seconds>0,"set --seconds for a finite log")
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock, ThreadPoolExecutor(max_workers=1) as jobs:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.bind(("",SOURCE[1]))
        sock.settimeout(.09)
        start=tlog=time.perf_counter()
        t=threading.Thread(target=rx.run,args=(sock,stop),daemon=True)
        t.start()
        previous=active=work=fixed=last_view=None
        yaw=.22
        right=False
        try:
            if not headless:
                cv2.namedWindow(MAIN,cv2.WINDOW_NORMAL)
                cv2.resizeWindow(MAIN,1185,585)
            while t.is_alive():
                now=time.perf_counter()
                if seconds and now-start>=seconds:break
                gen,frames,fps,counters=rx.read(now)
                if gen!=previous or not frames:
                    previous=gen
                    status="Waiting for complete Q6 frame"
                    if fixed is not None:
                        fixed=None
                        cv2.destroyWindow(VIEW)
                elif status.startswith("Waiting"):
                    status="Hardware stream" if cal else "Uncalibrated preview"
                if now-tlog>=1:
                    print(json.dumps(dict(seconds=round(now-start,2),complete_fps=round(fps,2),
                        latest=frames[-1]["frame_id"] if frames else None,counts=counters)),flush=True)
                    tlog=now
                if headless:
                    stop.wait(.05)
                    continue
                if work is not None and work.done():
                    task,work=work,None
                    if gen==active and frames:
                        try:fixed=task.result()
                        except Exception as exc:
                            fixed=(dict(source="OSV9",fpga_depth=True,reject=str(exc) or type(exc).__name__),None,None)
                        print(json.dumps(fixed[0],allow_nan=False,default=lambda x:x.tolist()),flush=True)
                        cv2.namedWindow(VIEW,cv2.WINDOW_NORMAL)
                        cv2.resizeWindow(VIEW,920,610)
                        cv2.imshow(VIEW,point_image(fixed,yaw))
                        status="Frozen sample   /   FPGA depth   /   diagnostic"
                current_view=(gen,frames[-1]["frame_id"] if frames else None,right,status)
                if current_view!=last_view:
                    cv2.imshow(MAIN,render(profile,frames,fps,counters,right,status))
                    last_view=current_view
                key=cv2.waitKey(7)&255
                if key in (27,ord("q")) or cv2.getWindowProperty(MAIN,cv2.WND_PROP_VISIBLE)<1:break
                if key==ord("r"):right=not right
                if key in (ord("a"),ord("d")) and fixed is not None:
                    yaw+=.08 if key==ord("d") else -.08
                    cv2.imshow(VIEW,point_image(fixed,yaw))
                if key in (ord("m"),ord("f")):
                    n=1 if key==ord("m") else 8
                    if cal is None:status="Calibration required for a metric point cloud"
                    elif work is not None:status="Busy"
                    elif len(frames)<n:status="Need contiguous verified pairs"
                    else:
                        if fixed is not None:
                            cv2.destroyWindow(VIEW)
                            fixed=None
                        active=gen
                        work=jobs.submit(snapshot,frames[-n:],cal)
                        status="Processing FPGA depth"
        finally:
            stop.set()
            t.join(timeout=.7)
            if not headless:cv2.destroyAllWindows()
        print(json.dumps(dict(source="OSV9",final=True,counts=dict(rx.dec.counts),error=rx.failure)),flush=True)
        if rx.failure:raise RuntimeError(rx.failure)
        if headless and not rx.dec.counts.get("complete"):raise RuntimeError("no complete frame")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--profile",type=Path,help="physical depth_profile.json from the matched PDS build")
    cli.add_argument("--calibration",type=Path)
    cli.add_argument("--audit",type=Path)
    cli.add_argument("--swap",action="store_true",help="diagnostic firmware with reversed eye order")
    cli.add_argument("--seconds",type=int,default=0)
    cli.add_argument("--headless",action="store_true")
    a=cli.parse_args()
    if any((a.profile,a.calibration,a.audit)):
        if a.swap or not all((a.profile,a.calibration,a.audit)):cli.error("provide profile + calibration + audit as a set")
        lock=ProfileLock(a.profile,a.calibration,a.audit)
        p=lock.profile
    else:p,lock=Profile(swap=a.swap),None
    if a.seconds<0:cli.error("negative duration")
    run(p,lock,a.seconds,a.headless)
