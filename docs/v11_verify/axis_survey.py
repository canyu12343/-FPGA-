"""Early nominal E98 wire diagnostic. No route or activation approval."""
from test_axial_path import (target,binary,check,address,verify,read,support,wire,np,Path,sha,
                             argparse,stimuli,view,witness,mi,time)
from axial_pins import vectors
from bringup import OrderedAudit
from concurrent.futures import ThreadPoolExecutor


def test(name,browser):
    ip,mac=address()
    binary(name,ip,mac)
    _,geom,grid=verify(name,ip,mac)
    v=vectors()["rows"][0]
    raw=read(target(name)/"0"/"packets.bin")
    check(len(raw)==8000*1494,"nominal size")
    rx=mi.MetricDecoder(geom.wire,grid,sha(grid))
    seq=[]
    frames=[]
    reference=[]
    for j in range(8000):
        f=rx.push(raw[j*1494+50:(j+1)*1494-4],wire.SOURCE,time.perf_counter())
        if f is None:continue
        old=v["raw"][len(seq)]
        prior=np.frombuffer(f["raw"],wire.DTYPE).copy()
        prior["conf"]=support.original(prior["disp_q"],prior["conf"])
        check(sha(prior.tobytes())==old["raw"] and f["certificate"]["tick"]==old["stamp"]
              and f["frame_id"]==old["seq"],"different pixels or stamp")
        a=witness(geom,f)
        proof=geom.check(f)
        frames.append(f)
        reference.append({k:v for k,v in a.items() if k!="ms"})
        check(not a["errors"] and proof["support"]==a["probe"]["axes"],"witness")
        seq.append(f["frame_id"])
        print("NOMINAL",seq[-1],proof["support"],f["certificate"]["alert_ticks"],
              round(a["ms"],2),flush=True)
        if seq[-1]==6:sample=f
    check(seq==[4,5,6,7,8] and rx.validated==5,"camera frames")
    for lanes in (1,2,3):
        out=[]
        start=time.perf_counter()
        with ThreadPoolExecutor(max_workers=lanes) as pool:
            audit=OrderedAudit(pool,geom,out,2*lanes)
            for item in frames*6:audit.add(item)
            audit.finish()
        duration=time.perf_counter()-start
        check(len(out)==30 and not audit.pending and audit.high<=2*lanes,"unbounded work")
        check(all({k:v for k,v in r.items() if k!="ms"}==reference[i%5]
                  for i,r in enumerate(out)),"concurrent witness drift")
        print("ORDERED",lanes,"jobs",len(out),"peak",audit.high,
              "rate",round(len(out)/duration,1),flush=True)
    if browser:view(geom,sample)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--browser",action="store_true")
    a=ap.parse_args()
    test(a.run,a.browser)
