"""One-shot route on saved synthetic E93 exposures. No network during direct controls."""
from consensus_predict import groups,folder,context,restore,require,get,native,argparse,Path,time
from geometry_v11 import dashboard as d,consensus_shot as op,measure as m
import threading,subprocess


class Receiver:
    failure=""
    closed=False
    def __init__(self,frames):
        self.frames=frames
        self.gen=1
        self.replace=None
        self.delay=0.

    def read(self,now):
        latest=now-self.delay
        # A synthetic stationary camera continues exposing during a
        # potentially slow fit. A single repeated ID must still time out.
        step=int(30*(now-self.clock)) if hasattr(self,"clock") else 0
        frames=[]
        for j,f in enumerate(self.frames):
            tick=(f["certificate"]["tick"]+899517*step)&0xffffffffffffffff
            c=dict(f["certificate"],tick=tick)
            frames.append(dict(f,frame_id=(f["frame_id"]+step)&0xffffffff,
                               certificate=c,seconds=latest-(7-j)/30.))
        return self.gen,frames,30.,dict(complete=8+step)


def demo(series,mode=0):
    require(series.startswith("Burst") and native.attach(),"test")
    root=groups(folder(series),0)[1]
    raw=get(root/"summary.json")
    *_,geom,_,_,proof=context(raw["inputs"]["key"])
    require(raw["inputs"]==proof and proof["generated_in_memory"] and not proof["physically_captured"],"source")
    frames=[restore(root,r,geom) for r in raw["frames"]]
    rx=Receiver(frames[1:9])
    if mode:rx.frames=frames[2:10]
    return d.Pipeline(rx,geom,methods=()),frames


def check(series):
    pipe,frames=demo(series)
    def reject(msg):
        meta,raw=op.take(pipe)
        require(not raw and not meta["ok"] and meta["why"]==msg,str(meta)[:100])
    rx=pipe.rx
    rx.closed=True
    reject("missing_frames")
    rx.closed=False
    rx.delay=.6
    reject("missing_frames")
    rx.delay=0.
    rx.frames=frames[1:8]
    reject("missing_frames")
    rx.frames=frames[:8]
    reject("moved_surface")
    rx.frames=frames[2:]
    reject("moved_surface")
    rx.frames=frames[1:9]
    old=rx.frames[4]
    rx.frames[4]=dict(old,frame_id=rx.frames[3]["frame_id"])
    reject("discontinuity")
    rx.frames[4]=dict(old,calib_id=0)
    reject("profile_change")
    rx.frames[4]=dict(old,crc32=old["crc32"]^1)
    reject("invalid raw frame")
    rx.frames[4]=dict(old,conf=old["conf"].copy())
    reject("detached plane")
    rx.frames[4]=dict(old,certificate=dict(old["certificate"],loc_error=True))
    reject("locator_error")
    rx.frames[4]=old
    raw_read=pipe.latest
    meta,raw=op.take(pipe)
    require(meta["ok"] and raw is frames[8]["raw"] and meta["key"]==d.tag(frames[8]),str(meta)[:120])
    b=meta["shots"]["rigid"]
    require(b["frame"]==meta["frame"]==m.identity(frames[8]) and b["consensus"]["samples"]==
                [m.identity(f) for f in frames[1:9]] and b["depth_proof"]["cells"]>=4 and
                not b["accuracy_verified"] and b["single_frame"] is False,"receipt")
    pipe.latest=lambda:(rx.gen+1,*raw_read()[1:])
    reject("profile_change")
    pipe.latest=lambda:(rx.gen,dict(frames[9],seconds=time.perf_counter()),30.,{})
    reject("moved_surface")
    pipe.latest=lambda:(rx.gen,dict(frames[3],seconds=time.perf_counter()),30.,{})
    reject("discontinuity")
    pipe.latest=lambda:(rx.gen,dict(frames[8],seconds=time.perf_counter()-.6),30.,{})
    reject("expired")
    print("PASS 8 identity bindings, raw endpoint, current support, timing, motion, CRC, invalidation")


def browser(series,invalid):
    pipe,_=demo(series,int(invalid))
    pipe.rx.clock=time.perf_counter()
    with d.Server(pipe,0) as server:
        html,mime=server.assets["/"]
        html=html.replace(b"<body>",b'<body data-test="static">')
        html=html.replace("实测标定 · 尺寸精度待实物核验".encode(),"合成测试".encode())
        server.assets["/"]=(html,mime)
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        try:
            subprocess.run(["node",Path(__file__).with_name("check_consensus.cjs"),server.origin,
                     "changed" if invalid else "stable"],timeout=85,check=True)
        finally:server.shutdown();thread.join(4)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("--browser",action="store_true")
    a=p.parse_args()
    if a.browser:
        browser(a.series,False)
        browser(a.series,True)
    else:check(a.series)
