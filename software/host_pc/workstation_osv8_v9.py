"""OSV8 camera monitor and deliberately separate CPU diagnostic snapshots.

Live input is always the fixed PG200 endpoint. There is no file, pattern or
simulation fallback. The second view is a frozen reference reconstruction,
never an FPGA disparity frame or a live metrology claim.
"""
import argparse,hashlib,json,os,socket,site,sys,threading,time
from pathlib import Path
from dataclasses import dataclass
from concurrent.futures import ThreadPoolExecutor
from collections import deque

for key in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS","MKL_NUM_THREADS","NUMBA_NUM_THREADS"):
    os.environ[key]="1"
import numpy as np
sys.path.append(site.getusersitepackages())
import cv2
from udp_cam_v8 import HEADER,W,H,PORT,SOURCE
ROOT=Path(__file__).resolve().parents[2]
sys.path.append(str(ROOT/"verification/teammate_field_kit"))
sys.path.append(str(ROOT/"verification/sim_python"))
from verify_dataset_integrity import calibration_ok
from temporal_v7 import static_pair,measurement_gate
cv2.setNumThreads(1)
MAIN="PG200  |  Live stereo  |  OSV8"
VIEW="PG200  |  Frozen CPU diagnostic"
STALE=.65
BORDER=(31,24,20)
WHITE=(244,241,230)
AQUA=(202,215,66)
ORANGE=(86,163,255)


class Calibration:
    def __init__(self,path):
        raw=path.read_bytes()
        cal=json.loads(raw.decode("utf-8-sig"))
        if (cal.get("image_size")!=[W,H] or cal.get("source_mode")!="osv8" or
            type(cal.get("swap_lr")) is not bool or len(cal.get("used_pairs") or [])<15 or
            not calibration_ok(cal,path.parent)):raise ValueError("need approved 640x480 OSV8 calibration and raw pairs")
        self.digest=hashlib.sha256(raw).hexdigest()
        self.path=path
        self.swap=cal["swap_lr"]
        p,q=[np.asarray(cal[k],float) for k in ("P1","P2")]
        self.cam=dict(fx=p[0,0],fy=p[1,1],cx=p[0,2],cy=p[1,2],
                      d_cx=p[0,2]-q[0,2],baseline_mm=-q[0,3]/q[0,0])
        self.maps=[]
        self.ok=[]
        for k in ("1","2"):
            matrices=[np.asarray(cal[s+k],float) for s in "KDRP"]
            x,y=cv2.initUndistortRectifyMap(*matrices,(W,H),cv2.CV_32FC1)
            self.maps.append((x,y))
            self.ok.append((x>=0)&(x<=W-1)&(y>=0)&(y<=H-1))

    def rectify(self,images):
        if hashlib.sha256(self.path.read_bytes()).hexdigest()!=self.digest:
            raise ValueError("calibration_changed_restart")
        return tuple(cv2.remap(im,*m,cv2.INTER_LINEAR) for im,m in zip(images,self.maps))


@dataclass(frozen=True)
class Pair:
    number:int
    seconds:float
    eyes:np.ndarray


class Reader:
    """Strict raster order. An incomplete frame invalidates the eight-pair history."""
    def __init__(self,swap=False):
        self.swap=swap
        self.lock=threading.Lock()
        self.recent=deque(maxlen=8)
        self.generation=0
        self.last_id=None
        self.last_time=None
        self.partial=None
        self.n=0
        self.bad=self.missing=self.accepted=self.foreign=0
        self.fps=0.
        self.reason="WAITING FOR REAL OSV8"

    def invalidate(self,message):
        with self.lock:
            if self.recent or self.partial is not None:self.generation+=1
            self.recent.clear()
            self.partial=None
            self.n=0
            self.fps=0.
            self.reason=message

    def expire(self,now):
        if self.last_time is not None and now-self.last_time>=STALE:
            self.invalidate("NO FRESH CAMERA PAIR")
            self.last_time=self.last_id=None
        if self.partial is not None and now-self.t0>=STALE:
            self.bad+=1
            self.invalidate("INCOMPLETE FRAME")

    def feed(self,packet,addr,now):
        if addr!=(SOURCE,PORT):
            self.foreign+=1
            return
        self.expire(now)
        if len(packet)!=HEADER.size+2*W:
            self.bad+=1
            self.invalidate("BAD PACKET")
            return
        magic,seq,y,h,w,kind=HEADER.unpack_from(packet)
        if (magic,h,w,kind)!=(b"OSV8",H,W,1) or y>=H:
            self.bad+=1
            self.invalidate("TEST MODE OR INVALID PACKET")
            return
        if y==0:
            if self.partial is not None:
                self.bad+=1
                self.invalidate("PARTIAL FRAME")
            if self.last_id is not None:
                delta=(seq-self.last_id)&0xffffffff
                if not 0<delta<0x80000000:
                    self.bad+=1
                    self.invalidate("REPEATED OR OLD FRAME")
                    return
                if delta!=1:
                    self.missing+=delta-1
                    self.invalidate("SEQUENCE GAP")
            self.partial=bytearray(W*H*2)
            self.start=seq
            self.t0=now
        if self.partial is None:return
        if self.start!=seq or self.n!=y:
            self.bad+=1
            self.invalidate("MISSING OR REORDERED ROW")
            return
        self.partial[y*2*W:(y+1)*2*W]=packet[HEADER.size:]
        self.n+=1
        if self.n==H:
            pair=np.frombuffer(self.partial,dtype=np.uint8).reshape(H,W,2).transpose(2,0,1)
            if self.swap:pair=pair[::-1]
            pair.flags.writeable=False
            with self.lock:
                if self.recent:
                    instant=1./max(.001,now-self.recent[-1].seconds)
                    self.fps=.85*self.fps+.15*instant if self.fps else instant
                self.recent.append(Pair(seq,now,pair))
                self.accepted+=1
                self.last_id=seq
                self.last_time=now
                self.partial=None
                self.n=0
                self.reason=""

    def read(self,now):
        with self.lock:
            frames=tuple(self.recent)
            reason=self.reason
            if frames and now-frames[-1].seconds>=STALE:
                frames=()
                reason="NO FRESH CAMERA PAIR"
            return self.generation,frames,dict(fps=self.fps,bad=self.bad,missed=self.missing,
                                              accepted=self.accepted,reason=reason)

    def listen(self,sock,stop):
        try:
            while not stop.is_set():
                try:
                    packet,addr=sock.recvfrom(2048)
                    self.feed(packet,addr,time.perf_counter())
                except socket.timeout:self.expire(time.perf_counter())
        finally:self.invalidate("CAMERA INPUT STOPPED")


def cloud(q,conf,l,cam):
    d=q.astype("f")/64.-cam["d_cx"]
    z=cam["fx"]*cam["baseline_mm"]/np.maximum(.01,d)
    ok=(q>0)&(q<65535)&(d>.25)&(z>=120)&(z<=4500)&((conf&0x12)==2)
    y,x=np.nonzero(ok)
    points=z[ok][:,None]*np.column_stack(((x-cam["cx"])/cam["fx"],(y-cam["cy"])/cam["fy"],np.ones(len(x))))
    if len(points)<100:raise ValueError("insufficient_raw_depth")
    # Store only measured pixels. Rendering is depth ordered, with no hole filling.
    return points.astype("f"),l[ok],float(ok.mean())


def calculate(items,cal):
    if len(items) not in (1,8):raise ValueError("require_1_or_8_pairs")
    for a,b in zip(items,items[1:]):
        if ((b.number-a.number)&0xffffffff)!=1 or not 0<b.seconds-a.seconds<STALE:raise ValueError("frame_gap")
    motion=None
    if len(items)==8:
        frames=np.asarray([s.eyes for s in items])
        _,motion=static_pair(frames)
        # Arithmetic mean before rectification, identical to the field replay.
        images=np.rint(np.mean(frames,axis=0)).astype("uint8")
    else:images=items[-1].eyes
    l,r=cal.rectify(images)
    from stereo_v6_golden import run_stereo_v6
    from metrology_v9 import measure_box_v9
    st=run_stereo_v6(l,r,dmax=96,frac=6,strict_mask=True,strict_c63=True,use_zncc=True,ok_l=cal.ok[0],ok_r=cal.ok[1])
    q,conf=st["ref_q"],st["ref_conf"]
    points,gray,coverage=cloud(q,conf,l,cal.cam)
    out=(measure_box_v9(l,r,q,conf_u8=conf,**cal.cam) if len(items)==8
         else dict(valid=False,reject_reason="single_frame_cloud_only"))
    gate=measurement_gate(out,disp_shape(q))
    if gate.get("valid") and out.get("publishable") and len(items)==8:
        dims=[float(out[k]) for k in ("L_mm","W_mm","H_mm")]
        if not np.isfinite(dims).all() or min(dims)<=0:raise ValueError("invalid_dimensions")
        verdict=dict(diagnostic_mm=dims)
    else:
        verdict=dict(reject="single_frame_cloud_only" if len(items)==1 else
                     str(gate.get("reject_reason") or "solver_veto"),veto=out.get("fit",{}).get("veto",[]))
    evidence=dict(source="OSV8",cpu_model="AD-Census + SGM + ZNCC11 D96 Q6",fpga_depth=False,
                  calibration=cal.digest,first=items[0].number,last=items[-1].number,pairs=len(items),
                  raw_coverage=coverage,motion=motion,**verdict)
    return evidence,points,gray


def disp_shape(q):
    if q.shape!=(H,W) or q.dtype!=np.uint16:raise ValueError("bad_q6")
    return q.shape


class Jobs:
    def __init__(self):
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix="cpu_reference")
        self.pending=None
        self.started=0.

    def start(self,epoch,frames,cal,n):
        if self.pending is not None:return "BUSY"
        if cal is None:return "NEED VERIFIED VGA CALIBRATION"
        if n not in (1,8) or len(frames)<n:return "WAIT FOR CONTIGUOUS PAIRS"
        self.epoch=epoch
        self.started=time.perf_counter()
        self.pending=self.pool.submit(calculate,frames[-n:],cal)
        return "RUNNING"

    def poll(self,epoch,fresh):
        if self.pending is None or not self.pending.done():return None
        f,self.pending=self.pending,None
        if not fresh or self.epoch!=epoch:return None
        try:
            e,p,g=f.result()
            e["seconds"]=time.perf_counter()-self.started
            return e,p,g
        except Exception as exc:
            return dict(reject=str(exc) or type(exc).__name__,fpga_depth=False),None,None

    def close(self):
        if self.pending is not None:self.pending.cancel()
        self.pool.shutdown(wait=True,cancel_futures=True)



def text(img,s,x,y,size=.59,color=WHITE,weight=1):
    cv2.putText(img,str(s),(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,weight,cv2.LINE_AA)


def blank(h,w):
    im=np.empty((h,w,3),np.uint8)
    im[:]=BORDER
    return im


def live_image(frames,stats,cal,status):
    image=blank(632,1280)
    text(image,"PG200    /    CAMERA PAIR",22,37,.79,AQUA,2)
    text(image,"VGA     640 x 480 per eye      OSV8     "+SOURCE,424,36,.60)
    text(image,f"{stats['fps']:.1f} fps" if frames else "OFFLINE",1100,38,.82,AQUA if frames else ORANGE,2)
    if frames:
        for e,a in enumerate(frames[-1].eyes):
            x=e*W
            image[57:57+H,x:x+W]=cv2.cvtColor(a,cv2.COLOR_GRAY2BGR)
            cv2.rectangle(image,(x+14,71),(x+118,102),BORDER,-1)
            text(image,("LEFT" if not e else "RIGHT") if cal else ("CAM 1" if not e else "CAM 2"),x+25,94,.62)
        text(image,f"LIVE   #{frames[-1].number}     burst {len(frames)}/8     gaps {stats['missed']}     errors {stats['bad']}",20,572,.61)
    else:
        text(image,stats["reason"] or "NO FRESH CAMERA PAIR",42,273,1.,ORANGE,2)
        text(image,"Check dedicated Ethernet, camera lock and test key. No saved frame displayed.",44,320,.72)
    text(image,"VGA CAL   "+cal.digest[:12] if cal else "PREVIEW ONLY    /    NO CALIBRATION",809,572,.61,AQUA if cal else ORANGE)
    text(image,status,20,610,.6,ORANGE)
    text(image,"M   cloud       F   static 8       A / D   rotate       Q   exit",644,610,.54)
    return image


def point_image(snapshot,yaw):
    im=blank(680,1024)
    evidence,points,gray=snapshot
    fpga=evidence.get("fpga_depth") is True and evidence.get("source")=="OSV9"
    header="FROZEN    /    FPGA DEPTH" if fpga else "FROZEN    /    CPU REFERENCE"
    text(im,header,21,35,.78,AQUA if fpga else ORANGE,2)
    text(im,"AD-Census    SGM    ZNCC11    D96    Q6",506,35,.61)
    if points is None:
        text(im,"REJECTED",32,290,1.,ORANGE,2)
        text(im,evidence["reject"][:90],32,335,.58)
        return im
    # Perspective camera orbits the median depth. A nearest-sample z-buffer
    # prevents the table or wall from painting over nearer surfaces.
    cx,cy,cz=np.median(points[::9],axis=0)
    x,y,z=(points-[cx,cy,cz]).T
    s,c=np.sin(yaw),np.cos(yaw)
    x,z=c*x+s*z,c*z-s*x
    a=.19
    y,z=np.cos(a)*y-np.sin(a)*z,np.sin(a)*y+np.cos(a)*z+cz*1.24
    valid=z>100
    u=np.rint(855*x/np.maximum(z,1.)+512).astype(int)
    v=np.rint(855*y/np.maximum(z,1.)+337).astype(int)
    visible=np.flatnonzero(valid&(u>=0)&(u<1024)&(v>=55)&(v<594))
    if len(visible):
        key=1024*v[visible]+u[visible]
        order=np.lexsort((z[visible],key))
        survivor=visible[order[np.r_[True,np.diff(key[order])!=0]]]
        distance=points[survivor,2]
        t=np.clip(.5+(cz-distance)/max(180.,.75*cz),0.,1.)
        rgb=cv2.applyColorMap(np.rint(50+159*t).astype("uint8"),cv2.COLORMAP_VIRIDIS)[:,0]
        im[v[survivor],u[survivor]]=np.clip(.65*rgb+.35*gray[survivor,None],0,255)
    depth="MEDIAN Q6" if fpga and evidence.get("pairs")==8 else "RAW DEPTH"
    text(im,f"PAIR   #{evidence['first']} - #{evidence['last']}      {depth} {evidence['raw_coverage']:.1%}      {evidence['seconds']:.2f} s",22,620,.62,AQUA)
    if "diagnostic_mm" in evidence:
        line="LAB ONLY     L %.1f     W %.1f     H %.1f mm"%tuple(evidence["diagnostic_mm"])
    else:line="DIMENSIONS WITHHELD    /    "+evidence["reject"][:68]
    text(im,line,22,658,.68,ORANGE,2)
    return im


def run(cal):
    rx=Reader(cal.swap if cal else False)
    jobs=Jobs()
    stop=threading.Event()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,8<<20)
        sock.bind(("",PORT))
        sock.settimeout(.12)
        thread=threading.Thread(target=rx.listen,args=(sock,stop),daemon=True)
        thread.start()
        last=previous=done=None
        yaw=.22
        status="Raw capture   /   no FPGA disparity in this stream"
        try:
            cv2.namedWindow(MAIN,cv2.WINDOW_NORMAL)
            cv2.resizeWindow(MAIN,1120,553)
            while thread.is_alive():
                ep,frames,stats=rx.read(time.perf_counter())
                if previous!=ep or not frames:
                    previous=ep
                    if done is not None:
                        cv2.destroyWindow(VIEW)
                        done=None
                    if not frames:status="No snapshot retained"
                    elif jobs.pending is None:status="Raw capture   /   no FPGA disparity in this stream"
                result=jobs.poll(ep,bool(frames))
                if result is not None:
                    done=result
                    print(json.dumps(done[0],allow_nan=False,default=lambda v:v.tolist()),flush=True)
                    status="Frozen diagnostic   /   CPU on real captured pair"
                    cv2.namedWindow(VIEW,cv2.WINDOW_NORMAL)
                    cv2.resizeWindow(VIEW,922,612)
                    cv2.imshow(VIEW,point_image(done,yaw))
                if done is not None and cv2.getWindowProperty(VIEW,cv2.WND_PROP_VISIBLE)<1:done=None
                show="CPU reference in progress" if jobs.pending else status
                new=(ep,frames[-1].number if frames else None,stats["reason"],show)
                if last!=new:
                    cv2.imshow(MAIN,live_image(frames,stats,cal,show))
                    last=new
                key=cv2.waitKey(12)&255
                if key in (27,ord("q")) or cv2.getWindowProperty(MAIN,cv2.WND_PROP_VISIBLE)<1:break
                if key in (ord("a"),ord("d")) and done is not None:
                    yaw+=.08 if key==ord("d") else -.08
                    cv2.imshow(VIEW,point_image(done,yaw))
                if key in (ord("m"),ord("f")) and frames:
                    status=jobs.start(ep,frames,cal,1 if key==ord("m") else 8)
                    if done is not None:
                        cv2.destroyWindow(VIEW)
                        done=None
        finally:
            stop.set()
            thread.join(timeout=.8)
            cv2.destroyAllWindows()
            jobs.close()
            print(json.dumps(dict(received=rx.accepted,errors=rx.bad,missing=rx.missing,foreign=rx.foreign)))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--calibration",type=Path,help="verified field-kit VGA calibration JSON, OSV8 mode")
    args=p.parse_args()
    run(Calibration(args.calibration) if args.calibration else None)
