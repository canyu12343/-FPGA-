"""Numeric-only framing diagnostics. No new camera socket, arrays never leave RAM."""
from http.client import HTTPConnection
from live_eyes import read_pair
from dev_pixels import cv2,np,time,require,Path,sha,stamp,store,RESULTS
from urllib.parse import quote
import argparse


def summary(a):
    if not a:return None
    return np.round(np.percentile(np.array(a,float),[0,50,95,100],axis=0),4).tolist()


def run(seconds):
    require(5<=seconds<=180,"measurement window")
    cv2.setNumThreads(1)
    h=HTTPConnection("127.0.0.1",18613,timeout=2)
    key="";previous=None;start=time.perf_counter();count=0
    stats=[dict(mean=[],fraction_dark=[],row_delta=[],mad=[],movement=[],corr=[]) for _ in range(2)]
    identity=None
    times=[]
    try:
        while time.perf_counter()-start<seconds:
            h.request("GET","/live?align=0&after="+quote(key,safe=""),headers={"X-OmniStereo":"osc9-v11"})
            r=h.getresponse()
            buf=r.read(3000000)
            if r.status!=200 or not r.getheader("Content-Type","").startswith("application/octet-stream"):
                time.sleep(.012)
                continue
            m,raw=read_pair(buf)
            if key==m["key"]:continue
            key=m["key"]
            frame=m["frame"]
            if identity is None:identity=(frame["cal"],frame["epoch"])
            require(identity==(frame["cal"],frame["epoch"]),"camera changed")
            times.append(time.perf_counter())
            count+=1
            pixels=np.frombuffer(raw,"u1").reshape(480,640,7)
            current=[np.ascontiguousarray(pixels[::2,::2,e],"f") for e in (0,1)]
            for i,eye in enumerate(current):
                row=stats[i]
                row["mean"].append(float(np.mean(eye)))
                row["fraction_dark"].append(float(np.mean(eye<5)))
                if previous is not None:
                    delta=eye-previous[i]
                    row["row_delta"].append(float(np.percentile(abs(delta.mean(1)),95)))
                    row["mad"].append(float(abs(delta).mean()))
                    (u,v),corr=cv2.phaseCorrelate(previous[i],eye)
                    row["corr"].append(corr)
                    if corr>.35:row["movement"].append(float(np.hypot(u,v)*2))
            previous=current
            time.sleep(.041)
    finally:h.close()
    require(count>=2,"no verified camera pairs")
    result=dict(first_sec=times[0]-start,span=times[-1]-times[0],pairs=count,interval_ms=summary(list(np.diff(times)*1000)),
        eyes=[{k:summary(v) for k,v in stat.items()} for stat in stats],order=["min","median","p95","max"])
    path=RESULTS/("framing_"+stamp())
    path.mkdir()
    store(path/"summary.json",dict(source=sha(Path(__file__)),**result),True)
    print(path.name,result)


if __name__=="__main__":
    a=argparse.ArgumentParser()
    a.add_argument("--seconds",type=int,default=15)
    run(**vars(a.parse_args()))
