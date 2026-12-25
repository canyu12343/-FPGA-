"""Live hardware only. L/R/Q6 on UDP v5 with one explicitly bound calibration per epoch."""
import argparse
import json
import site
import socket
import sys
import threading
from collections import deque
import time
from pathlib import Path
import numpy as np
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())
import cv2
from udp_v5 import FrameGroupAssemblerV5, HDR_STRUCT
from live_tasks_v9 import SnapshotWorker

MAIN="PG200 / Stereo"
CLOUD="PG200 / Point cloud"
SNAP="PG200 / Frozen measurement"


class Live:
    def __init__(self,config):
        self.cfg=config
        self.asm=FrameGroupAssemblerV5(.35)
        self.history=deque(maxlen=8)
        self.last=None
        self.ts=0
        self.skipped=self.invalid=self.repeated=0
        self.current=None
        self.generation=0
        self.fps=0.
        self.failed={}
        self.validated=bool(config.get("calib_id")) and config.get("rectified") is True
        self.intr={k:float(config[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx")}
        if not self.validated or not all(np.isfinite(list(self.intr.values()))) or min(
                self.intr[k] for k in ("fx","fy","baseline_mm"))<=0:
            raise ValueError("require explicit rectified stereo calibration")
        if not (0<config["width"]<=1280 and 0<config["height"]<=720 and
                0<=config["cfg_epoch"]<=65535):
            raise ValueError("calibration extent/epoch")

    def feed(self,pkt,now):
        if len(pkt)<24:
            self.invalid+=1
            return
        _,_,kind,fid,ep,_,_,_,w,h,frac,flags=HDR_STRUCT.unpack_from(pkt)
        if (kind not in (1,2,3) or (w,h,frac,ep)!=(self.cfg["width"],self.cfg["height"],6,self.cfg["cfg_epoch"])
                or flags&0x70!=0x70):
            self.invalid+=1
            return
        # Epoch is fixed for the entire session. Disallow reordering beyond
        # completion, including a stale or wrapped ID on device reboot.
        if self.last is not None and not 0<((fid-self.last)&0xffffffff)<0x80000000:
            self.repeated+=1
            return
        if fid in self.failed:
            return
        key=fid,ep
        if len(self.asm.slots)>=5 and key not in self.asm.slots:
            del self.asm.slots[next(iter(self.asm.slots))]
            self.invalid+=1
        stats=self.asm.stats
        pre=stats["dup_conflict"]+stats["meta_mismatch"]
        frame=self.asm.push_packet(pkt,now)
        if stats["dup_conflict"]+stats["meta_mismatch"]>pre:
            self.failed[fid]=True
            if len(self.failed)>16: del self.failed[next(iter(self.failed))]
        if frame is None: return
        if self.last is not None:
            self.skipped+=((fid-self.last)&0xffffffff)-1
            self.fps=.8*self.fps+.2/max(.001,now-self.ts)
        if self.current is not None and (now-self.ts>=.65 or frame["flags"]!=self.current[1]["flags"]):
            self.generation+=1
            self.history.clear()
            self.fps=0.
        frame["stream_generation"]=self.generation
        self.ts=now
        self.last=fid
        self.history.append((now,frame))
        self.current=(now,frame)

    def get(self,now):
        item=self.current
        return item[1] if item and now-item[0]<.65 else None


def project(frame,intr):
    d=frame["disp_q"].astype('f')/64-intr['d_cx']
    z=intr["fx"]*intr["baseline_mm"]/np.maximum(.001,d)
    good=(frame["disp_q"]>0)&(frame["disp_q"]!=65535)&(d>0)&(z>120)&(z<4500)
    lut=cv2.applyColorMap(np.uint8(np.clip(d*3,0,255)),cv2.COLORMAP_TURBO)
    lut[~good]=0
    return z,good,lut


def cloud_view(frame,intr,yaw):
    z,ok,lut=project(frame,intr)
    view=np.full((540,960,3),(24,18,14),np.uint8)
    v,u=np.nonzero(ok[::3,::3])
    if not len(u): return view,lut,0.
    u*=3;v*=3
    depth=z[v,u]
    x=(u-intr["cx"])*depth/intr["fx"]
    y=(v-intr["cy"])*depth/intr["fy"]
    scale=750/max(120,np.median(depth))
    dz=depth-np.median(depth)
    xp=((np.cos(yaw)*x+np.sin(yaw)*dz)*scale+480).astype(int)
    yp=((y*.95-.28*dz)*scale+270).astype(int)
    use=(xp>=0)&(yp>=0)&(xp<960)&(yp<540)
    view[yp[use],xp[use]]=lut[v[use],u[use]]
    return cv2.dilate(view,np.ones((2,2),np.uint8)),lut,ok.mean()


def run(cfg,source,port,geometry_v7=False):
    live=Live(cfg)
    if geometry_v7:
        from metrology_v7 import measure_box_v7 as measure
    else:
        from metrology_v71 import measure_box_v71 as measure
    worker=SnapshotWorker(live.intr,measure)
    cv2.setNumThreads(1)
    stop=threading.Event()
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,8<<20)
    sock.bind(("",port))
    sock.settimeout(.2)
    def receive():
        while not stop.is_set():
            try:
                pkt,peer=sock.recvfrom(2048)
            except socket.timeout:
                continue
            if peer[0]==source: live.feed(pkt,time.monotonic())
    reader=threading.Thread(target=receive,daemon=True)
    reader.start()
    yaw=.2
    session=None
    frozen=False
    cv2.namedWindow(MAIN,cv2.WINDOW_NORMAL)
    cv2.namedWindow(CLOUD,cv2.WINDOW_NORMAL)
    cv2.resizeWindow(MAIN,960,650)
    cv2.resizeWindow(CLOUD,960,540)
    cv2.moveWindow(CLOUD,980,20)
    last=None
    try:
        while reader.is_alive():
            frame=live.get(time.monotonic())
            current=None if frame is None else frame["stream_generation"]
            if session!=current:
                worker.invalidate()
                last=None
                session=current
                if frozen:
                    try:cv2.destroyWindow(SNAP)
                    except cv2.error:pass
                    frozen=False
            done=worker.poll()
            if done is not None and frame is not None and done.frame["stream_generation"]==current:
                result=done.result
                fid=done.frame["frame_id"]
                print(json.dumps(dict(frame=fid,action=done.action,seconds=round(done.elapsed,3),
                                      cfg_epoch=done.frame["cfg_epoch"],calib_id=cfg["calib_id"],
                                      measurement=result),default=lambda v:v.tolist()),flush=True)
                if done.action!="desk":
                    msg=(f"L {result['L_mm']:.1f}   W {result['W_mm']:.1f}   H {result['H_mm']:.1f} mm"
                         if result["valid"] else "REJECTED   "+result["reject_reason"])
                    snap=cv2.resize(done.frame["left"],(960,540))
                    cv2.rectangle(snap,(0,0),(960,60),0,-1)
                    cv2.putText(snap,f"SNAPSHOT #{fid}  {done.action}  {msg}",(20,40),0,.7,255,2)
                    cv2.imshow(SNAP,snap)
                    frozen=True
                last=None
            if frame is None:
                canvas=np.zeros((540,960,3),np.uint8)
                cv2.putText(canvas,"NO FRESH L / R / Q6   |   DATA INVALID",(90,250),0,1,(70,150,255),2)
                cv2.imshow(MAIN,canvas); cv2.imshow(CLOUD,canvas)
                last=None
            elif last!=frame["frame_id"]:
                last=frame["frame_id"]
                cloud,lut,ratio=cloud_view(frame,live.intr,yaw)
                l,r=[cv2.cvtColor(cv2.resize(frame[k],(480,270)),cv2.COLOR_GRAY2BGR)
                     for k in ("left","right")]
                stats=live.asm.stats
                panel=np.full((270,480,3),(30,23,17),np.uint8)
                for j,line in enumerate([f"FPGA UDP   {source}   {live.fps:.1f} fps",
                        f"Frame {last}   epoch {frame['cfg_epoch']}   Q6",
                        f"Cal {cfg['calib_id']}    desk {'LOCKED' if worker.prior is not None else 'NEEDED'}",
                        f"Coverage {ratio:.1%}   skipped {live.skipped}",
                        f"CRC {stats['crc_err']}   expired {stats['groups_dropped_timeout']}   bad {live.invalid}",
                        ("BUSY   "+worker.action if worker.action else "A/D rotate   E desk   M single   F static 8")]):
                    cv2.putText(panel,line,(14,34+40*j),0,.58,(222,234,239),1,cv2.LINE_AA)
                cv2.imshow(MAIN,np.vstack((np.hstack((l,r)),np.hstack((cv2.resize(lut,(480,270)),panel)))))
                cv2.putText(cloud,f"Frame {last}   |   mm   |   local calibration",(24,36),0,.7,(235,235,235),1)
                cv2.imshow(CLOUD,cloud)
            key=cv2.waitKey(15)&255
            if key in (27,ord('q')) or min(cv2.getWindowProperty(w,cv2.WND_PROP_VISIBLE) for w in (MAIN,CLOUD))<1:
                break
            if key in (97,100):
                yaw+=.08 if key==100 else -.08
                last=None
            if key in (101,109,102) and frame is not None:
                try:
                    history=live.history.copy()
                    if not history or history[-1][1]["stream_generation"]!=session:
                        raise ValueError("stream_changed")
                    worker.submit(history,{101:"desk",109:"measure",102:"static"}[key],time.monotonic())
                    if frozen:
                        try:cv2.destroyWindow(SNAP)
                        except cv2.error:pass
                        frozen=False
                    last=None
                except ValueError as exc:
                    print("REJECT",exc,flush=True)
    finally:
        stop.set()
        reader.join(.5)
        sock.close()
        cv2.destroyAllWindows()
        worker.close()


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--source",required=True)
    p.add_argument("--port",type=int,default=5005)
    p.add_argument("--calibration",type=Path,required=True)
    p.add_argument("--geometry-v7",action="store_true",help="opt in to the external-data geometry candidate")
    a=p.parse_args()
    run(json.loads(a.calibration.read_text(encoding="utf-8")),a.source,a.port,a.geometry_v7)
