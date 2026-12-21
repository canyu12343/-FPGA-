"""Optional read-only OSC9 calibrated VGA position monitor.

Requires exclusive use of UDP 52010. Use the signed V9 station for recording
and all official results. There is no camera emulator or disk source here.
"""
from pathlib import Path
import sys,os
for var in ("MKL_NUM_THREADS","OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","NUMBA_NUM_THREADS"):
    os.environ[var]="1"
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import argparse,time,socket,threading,math
from concurrent.futures import ThreadPoolExecutor
from geometry_v10.preview_lane import PreviewLane
from workstation_depth_v9 import ProfileLock,cv2,np,STALE
from contest_station_v9 import profile
from contest_record_v9 import Receiver,dump
from udp_contest_v9 import SOURCE

TITLE="OmniStereo / Q6 surface preview"
COLOR=(87,223,176)
WHITE=(240,243,245)
MUTED=(186,179,163)
PRIOR=(255,164,95)

def valid(item,gen,frames,now):
    if item is None or not frames:return False
    e=item[1]
    return (e["receiver_epoch"]==gen and e["frame_key"][0]==frames[-1]["generation"] and
            e["stamp"]<=frames[-1]["seconds"] and 0.<=now-e["stamp"]<STALE)

def render(item,gen,frames,now,fps,stats):
    canvas=np.full((480,975,3),[29,23,17],np.uint8)
    def text(x,y,label,color=WHITE,scale=.57,width=1):
        cv2.putText(canvas,label,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,width,cv2.LINE_AA)
    text(662,40,"PG200    /    OSC9",COLOR,.64,2)
    text(662,74,"VISIBLE SURFACE    /    PREVIEW",MUTED,.48)
    text(662,419,"VGA   |   Q6    %5.1f RX fps"%fps,MUTED)
    text(662,453,"Received %d    Shown %d"%(stats["received"],stats["completed"]),MUTED,.50)
    show=valid(item,gen,frames,now)
    if not show:
        if frames and 0.<=now-frames[-1]["seconds"]<STALE:
            canvas[:,:640]=cv2.cvtColor(frames[-1]["left"],cv2.COLOR_GRAY2BGR)
            text(662,139,"Waiting for position",MUTED)
        else:text(662,139,"No fresh frame",MUTED)
        return canvas
    left,e=item
    canvas[:,:640]=cv2.cvtColor(left,cv2.COLOR_GRAY2BGR)
    text(662,119,"Frame %08X"%e["frame_key"][3],WHITE)
    if e["found"]:
        p=e["position"]
        def draw(a,color):
            b=list(map(int,a["box"]))
            cv2.rectangle(canvas,tuple(b[:2]),tuple(b[2:]),color,1,cv2.LINE_AA)
            cv2.drawMarker(canvas,(int(round(a["u"])),int(round(a["v"]))),color,cv2.MARKER_CROSS,16,2,cv2.LINE_AA)
        if e["route"]=="resampled":
            draw(e["initial"],PRIOR)
            text(662,188,"Original detection",PRIOR,.55)
        draw(p,COLOR)
        text(662,159,"Q6 centroid  /  "+e["route"],COLOR,.57)
        for j,(axis,x) in enumerate(zip("XYZ",p["xyz_mm"],strict=True)):
            text(662,232+40*j,f"{axis}    {x:9.2f}  mm",WHITE,.74)
    else:
        text(662,164,"No object confirmed",MUTED)
        text(662,196,str(e["reason"])[:32],MUTED,.45)
    text(662,358,"%5.1f ms   host compute"%e["compute_ms"],MUTED,.52)
    text(662,383,"%5.1f ms   last packet to poll"%e["last_packet_to_poll_ms"],MUTED,.52)
    return canvas

def loop(rx,lock,seconds,headless):
    start=time.perf_counter()
    last=None
    last_key=None
    tlist=[]
    frames_seen=0
    with ThreadPoolExecutor(max_workers=1,thread_name_prefix="surface") as pool:
        lane=PreviewLane(lock,pool)
        try:
            while time.perf_counter()-start<seconds:
                if rx.closed:raise RuntimeError(rx.failure or "receiver_closed")
                gen,frames,fps,counts=rx.read(time.perf_counter())
                receipts,_=rx.drain()
                frames_seen+=len(receipts)
                event=lane.poll(gen,frames)
                now=time.perf_counter()
                if event is not None and valid(event,gen,frames,now):
                    last=event
                    tlist.append(event[1]["compute_ms"])
                    if headless:print(dump(event[1]),flush=True)
                if last and not valid(last,gen,frames,now):last=None
                if headless:
                    time.sleep(.002)
                    continue
                # Draw a snapshot only on change, including expiry or disconnection.
                key=(gen,None if not frames else frames[-1]["seconds"],None if not last else last[1]["frame_key"])
                if key!=last_key:
                    lane.stats["received"]=frames_seen
                    cv2.imshow(TITLE,render(last,gen,frames,now,fps,lane.stats))
                    last_key=key
                if cv2.waitKey(2)&255 in (27,ord("q")):break
                if cv2.getWindowProperty(TITLE,cv2.WND_PROP_VISIBLE)<1:break
        finally:
            lane.close()
            if not headless:cv2.destroyAllWindows()
        lock.check()
        if rx.failure:raise RuntimeError(rx.failure)
        return dict(observer=dict(lane.stats),complete_frames=frames_seen,details=dict(rx.dec.counts),
                    compute_p50_p90_ms=np.percentile(tlist,[50,90]).tolist() if tlist else None,
                    shown_or_logged=len(tlist),field_verified=False,official_measurement=False)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ("profile","calibration","audit"):parser.add_argument("--"+key,type=Path,required=True)
    parser.add_argument("--seconds",type=float,default=60.)
    parser.add_argument("--headless",action="store_true")
    a=parser.parse_args()
    if not math.isfinite(a.seconds) or not 0.<a.seconds<=3600:parser.error("select a duration in (0, 3600] seconds")
    cv2.setNumThreads(1)
    lock=ProfileLock(a.profile,a.calibration,a.audit)
    rx=Receiver(profile(lock))
    stop=threading.Event()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.bind(("",SOURCE[1]))
        sock.settimeout(.045)
        worker=threading.Thread(target=rx.run,args=(sock,stop),daemon=True)
        worker.start()
        try:result=loop(rx,lock,a.seconds,a.headless)
        finally:
            stop.set()
            worker.join(timeout=2.)
        if worker.is_alive():raise RuntimeError("receiver_busy")
    print(dump(result))
    return 0 if result["shown_or_logged"] else 2

if __name__=="__main__":raise SystemExit(main())
