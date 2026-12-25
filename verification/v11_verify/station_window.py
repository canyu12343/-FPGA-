"""Read-only, no extra UDP receiver. Compare complete station frames to NIC deltas."""
from http.client import HTTPConnection
import time,json,argparse
from pathlib import Path
from transport_stats import Cable
from datetime import datetime


def status():
    h=HTTPConnection("127.0.0.1",18613,timeout=2.)
    try:
        h.request("GET","/status",headers={"X-OmniStereo":"osc9-v11"})
        r=h.getresponse()
        if r.status!=200:raise RuntimeError("station failed")
        v=json.loads(r.read(1048576))
    finally:h.close()
    return dict(counts=v["counts"],frame=v.get("frame"),live=v.get("live"))


def run(interface,seconds):
    if not 10<=seconds<=1800:raise ValueError("duration")
    nic=Cable(interface)
    samples=[]
    until=time.monotonic()+seconds
    while True:
        a=nic.read()
        try:v=status()
        except (ConnectionError,TimeoutError):v=None
        b=nic.read()
        samples.append(dict(a=a,b=b,value=v))
        t=until-time.monotonic()
        if t<=0:break
        time.sleep(min(t,1.))
    good=[i for i in samples if i["value"] and i["value"]["live"] and i["value"]["frame"]]
    if len(good)<2:raise RuntimeError("no comparable rows")
    begin,end=good[0],good[-1]
    x,y=[row["value"] for row in (begin,end)]
    f,g=x["frame"],y["frame"]
    gap=(g["id"]-f["id"])&0xffffffff
    dt=((int(g["tick"])-int(f["tick"]))&0xffffffffffffffff)/27000000
    if not (0<gap<2**31 and .025*gap<dt<.05*gap and
            (f["epoch"],f["cal"])==(g["epoch"],g["cal"])):raise ValueError("not same run")
    d={k:y["counts"].get(k,0)-x["counts"].get(k,0) for k in set(x["counts"])|set(y["counts"])}
    if min(d.values())<0 or d["complete"]>gap:raise ValueError("receiver restart")
    stats=dict(seconds=dt,sensor=gap,observed=d["complete"],missing=gap-d["complete"],
               sensor_hz=gap/dt,observed_hz=d["complete"]/dt,counters=d,
               mac={k:end["b"][k]-begin["a"][k] for k in ("drops","rx","errors")},
               samples=len(samples),live=len(good),first=f["id"],last=g["id"])
    root=Path(__file__).resolve().parents[2]/"board_test_kit/results_v11"
    dest=root/datetime.now().strftime("station_window_%Y%m%d_%H%M%S_%f")
    dest.mkdir()
    with (dest/"summary.json").open("x") as h:json.dump(dict(stats=stats,samples=samples),h,allow_nan=False)
    print(dest.name,json.dumps(stats))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--interface",type=int,required=True)
    p.add_argument("--seconds",type=int,default=120)
    run(**vars(p.parse_args()))
