"""Replay synthetic OSC9 bytes through the calibrated live decoder and both browser views."""
from axial_pins import (target,binary,check,address,verify,inspect,read,support,wire,np,Path,sha,
                         argparse,subprocess,stimuli)
from bringup import witness
from test_station import dash,Synthetic
from live_binding import mi
import threading
import time


def view(cam,frame):
    f=dict(frame,seconds=time.perf_counter())
    pipe=dash.Pipeline(Synthetic(f),cam)
    pipe.hz=30.
    with dash.Server(pipe,0) as server:
        page,mime=server.assets["/"]
        server.assets["/"]=(page.replace(b"<body>",b'<body data-test="axial">').replace(
             "实测标定 · 尺寸精度待实物核验".encode(),"合成曝光 · 引脚回放".encode()),mime)
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        try:
            subprocess.run(["node",Path(__file__).with_name("check_axial.cjs"),server.origin,
                            "--synthetic"],check=True,timeout=80)
        finally:server.shutdown()


def run(name,browser,indices):
    ip,mac=address()
    binary(name,ip,mac)
    _,geom,grid=verify(name,ip,mac)
    ref=np.frombuffer(stimuli(),"u1").reshape(5,480,640,2)
    v=np.arange(256,dtype="u2")
    red=v>>3
    green=v>>2
    luma=(((red*8+red//4)+(green*4+green//16))//2).astype("u1")
    ref=luma[ref]
    sample=None
    for k in indices:
        check(0<=k<8,"stimulus")
        result=inspect(name,k,ip,mac)
        blob=read(target(name)/str(k)/"packets.bin")
        dec=mi.MetricDecoder(geom.wire,grid,sha(grid))
        accepted=[]
        for j in range(result["total"]):
            f=dec.push(blob[j*1494+50:(j+1)*1494-4],wire.SOURCE,time.perf_counter())
            if f is None:continue
            i=f["frame_id"]-4
            a=witness(geom,f)
            check(not a["errors"] and a["probe"]["axes"]==result["supported"][len(accepted)],"witness")
            check(np.array_equal(f["raw_left"],ref[i,:,:,0]) and
                  np.array_equal(f["raw_right"],ref[i,:,:,1]),"wrong raw pixels")
            accepted.append(i+4)
            if i==2 and k==0:sample=f
        check(accepted==result["accepted"] and dec.validated==len(accepted),"full decoder")
        print("CHECK",k,accepted,result["supported"],result["prefix"],result["peak"],
              "max_alert_ticks",max(result["alert_ticks"]),flush=True)
    if sample is not None:
        a=sample["conf"].copy()
        a[150,360]^=1
        try:geom.check(dict(sample,conf=a))
        except ValueError:pass
        else:raise ValueError("flipped axis flag accepted")
    if browser:
        check(sample is not None,"nominal trial needed")
        view(geom,sample)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--browser",action="store_true")
    ap.add_argument("--indices",nargs="+",type=int,default=list(range(8)))
    a=ap.parse_args()
    run(a.run,a.browser,a.indices)
