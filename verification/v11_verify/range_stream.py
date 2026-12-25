"""Frozen engineering sweep: analytic distorted raw rays -> compiled PG200 logic -> OSC9.

Synthetic test only, no socket or file input for sensor pixels. Neither a learner
nor a tuning set. The scorer and the reconstruction are separate invocations.
The sealed raw records include only regenerated synthetic images.
"""
from flight_build import check
from flight_verify import inputs,SCENES,LENGTH,COUNT,fixture,mi,scene,wire,region_oracle,parse
from dev_pixels import (ROOT,WORK,Path,get,sha,require,stamp,store,np,cv2,os,sys,time,json,hashlib)
from contextlib import contextmanager
import math,re,subprocess,argparse

# Six fixtures per distance with a pair of poses and one empty reference each.
# Ground plane and sensor mounting stay fixed within a triplet. Textures are
# functions of world coordinates in the existing analytic sensor renderer.
STYLES=(
    ("print",154,88,91,25,31,-49,0.),
    ("white",170,83,92,21,-35,54,.003),
    ("thin",145,50,64,30,18,62,-.023),
    ("upright",118,77,170,16,28,-61,.012),
    ("shallow",193,104,99,12,9,-47,0.),
    ("large",257,142,157,33,-21,38,-.015))
DIST=(500,1000,2000,3000)
SENSORS=("raw_left","raw_right","left","right","disp_q","conf")
N=10

def recipe(index):
    # Each batch of ten ends with an additional empty control or a cut case.
    z=DIST[index//2]
    for tag,L,W,H,pitch,t0,t1,shift in STYLES[3*(index%2):3*(index%2)+3]:
        for mode,angle in enumerate((t0,t0,t1)):
            yield (tag,mode,(L,W,H,z,angle,pitch,shift*z,mode==0))
    if index%2:
        yield ("cut",3,(185,88,119,z,28,24,.50*z,False))
    else:yield ("empty",3,(185,88,119,z,28,24,0.,True))

@contextmanager
def generated(tag,args):
    # Never update the original fixture module or any sealed file on disk.
    name="white" if tag=="white" else "near"
    original=fixture.CASES[name]
    try:
        fixture.CASES[name]=args
        yield name
    finally:fixture.CASES[name]=original

def folder(label):
    require(re.fullmatch(r"[A-Za-z0-9]{1,24}",label),"test series")
    d=WORK/("generated_"+label)
    require(d.resolve()==d,"redirected output")
    return d

def identity(key):
    d,exe,meta=check(key)
    fmt,grid,v,proof,_=inputs(d,exe,meta,False)
    return d,exe,fmt,grid,v,dict(board=meta["run"],key=key,recipe=sha(Path(__file__)),reference=proof,
                          generated_in_memory=True,physically_captured=False,
                          camera={k:fmt.cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx")})

def batch(folder,k,context):
    d,exe,fmt,grid,calibration,proof=context
    name=folder/("group_%02d"%k)
    if (name/"summary.json").exists():
        proof0=get(name/"summary.json")
        require(proof0["inputs"]==proof and proof0["k"]==k and len(proof0["frames"])==N and
                all(sha(name/r["pixels"])==r["hash"] for r in proof0["frames"]),"existing group changed")
        return
    require(not name.exists(),"incomplete group exists")
    test=list(recipe(k))
    first=(0xfffffffb+k*31)&0xffffffff
    phase=(3+7*k)%27
    period,line=899517,1829
    start=time.perf_counter()
    raw=[]
    print("RENDER",k,len(test),stamp(),flush=True)
    for tag,mode,args in test:
        with generated(tag,args) as label:raw.append(fixture.canvas(calibration,label))
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    proc=subprocess.run([exe,*map(str,(phase,first,N,line,period))],input=b"".join(r.tobytes() for r in raw),
                       capture_output=True,cwd=d,env=env,timeout=2600)
    trace=proc.stderr.decode("ascii","replace").strip()
    require(proc.returncode==0 and len(proc.stdout)==N*LENGTH,"RTL failed "+trace[-400:])
    log=trace.splitlines()
    require(len(log)==N+1 and log[-1].startswith("TOTAL "),"incomplete trace")
    n,packets,size,peak,slip,held,water=map(int,log[-1].split()[1:])
    require((n,packets,size)==(N,N*COUNT,N*LENGTH) and peak<=32 and
            0<slip<=18500 and held>=N-1 and water<=16,"drain or overrun")
    digest=hashlib.sha256(grid).hexdigest()
    decoder=mi.MetricDecoder(fmt.wire,grid,digest)
    records=[]
    for i,(tag,mode,args) in enumerate(test):
        require(log[i].startswith("FRAME "),"frame trace")
        seq,wait,latency,used,raw_hi,led,rank,regions,lines_hi,tick=map(int,log[i].split()[1:])
        pkt=proc.stdout[i*LENGTH:(i+1)*LENGTH]
        fresh=parse(pkt,mi.MetricDecoder(fmt.wire,grid,digest))
        for j in range(COUNT):
            body=pkt[j*1494+50:(j+1)*1494-4]
            frame=decoder.push(body,wire.SOURCE,100+(i+j/COUNT)*period/27000000)
            require((frame is not None)==(j==COUNT-1),"receiver mismatch")
        require(seq==frame["frame_id"]==(first+i)&0xffffffff and fresh["raw"]==frame["raw"] and
                tick==frame["certificate"]["tick"] and raw_hi<=32768 and latency<=period+18500,
                "pixel, counter or tick mismatch")
        if i:require((tick-records[-1]["tick"])&0xffffffffffffffff==period,"frame gap")
        require(all(np.array_equal(frame[SENSORS[eye]],raw[i][:,:,eye]) for eye in (0,1)),"camera order")
        codes,stats,support=scene.candidates(fmt,frame["disp_q"],frame["conf"])
        oracle=region_oracle.topology(codes)
        oracle.update(stats,support_rows=support)
        c=frame["certificate"]
        require(oracle["crc"]==rank and oracle["components"]==regions and
                c["commit_ticks"]==latency and (1,2,4,6)[c["global_alert"]]==led,"CCL/LED")
        check=fmt.check(frame)
        records.append(dict(seq=seq,tick=tick,crc=frame["crc32"],pixels="synthetic_%02d.bin"%i,
           hash=hashlib.sha256(frame["raw"]).hexdigest(),status=c,oracle=oracle,
           proposal=check["proposal"],expected_index=k*N+i))
    require(decoder.validated==N and dict(decoder.counts)=={"complete":N},"decoder events")
    name.mkdir()
    for i,r in enumerate(records):
        pkt=proc.stdout[i*LENGTH:(i+1)*LENGTH]
        source=parse(pkt,mi.MetricDecoder(fmt.wire,grid,digest))
        with (name/r["pixels"]).open("xb") as f:f.write(source["raw"])
        require(sha(name/r["pixels"])==r["hash"],"synthetic digest")
    dt=time.perf_counter()-start
    store(name/"summary.json",dict(inputs=proof,k=k,frames=records,packets=packets,octets=size,
          peak=peak,slip=slip,wall_s=dt,trace=trace))
    print("PASS",k,n,"frames",packets,"packets",round(dt,1),"seconds",flush=True)

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("binary")
    ap.add_argument("tag")
    ap.add_argument("--groups",type=int,choices=range(8),nargs="+",default=list(range(8)))
    a=ap.parse_args()
    target=folder(a.tag)
    target.mkdir(exist_ok=True,parents=True)
    mi.build()
    context=identity(a.binary)
    for k in a.groups:batch(target,k,context)
    print("COMPLETED",a.tag,a.groups,flush=True)
