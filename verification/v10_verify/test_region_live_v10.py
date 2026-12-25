"""No hardware, capture, or device I/O. Stress the host verifier."""
from region_live_v10 import (topology,np,cv2,Parser,reconcile,need,Path,ROOT,sys,
                             version,sha,stats,json,time,save,datetime,ARCHIVE)
from region_wire_test import coded
from component_sim_v10 import compute
from copy import deepcopy
import struct,itertools

def rasters():
    rng=np.random.default_rng(265269)
    for shape,count in [((11,33),220),((77,199),65),((480,640),20),((720,1280),3)]:
        y,x=np.mgrid[:shape[0],:shape[1]]
        for k in range(count):
            if k==0:q=np.where((x+y)%2==0,6080,65535)
            elif k==1:q=np.full(shape,64)
            elif k==2:q=np.full(shape,65535)
            elif k==3:q=np.where((x%5<4)&(y%5<4),1000+x+y,65535)
            else:
                g=rng.choice([0,63,64,6080,6081,65535],size=shape)
                q=np.where(rng.random(shape)<rng.uniform(0,1),g,rng.integers(64,6081,size=shape))
            yield np.ascontiguousarray(q,dtype="u2")

def wire():
    # A C1 + D1 pair, including ID wrap, and no pixel evidence whatsoever.
    rows,samples,probes,records=[],[],[],[]
    parser=Parser()
    epoch=89
    check=dict(fg=150,components=15,largest=50,crc=0x39a54da5,hits=15)
    for i in range(124):
        key=(i-64)&0xffffffff
        ts=i*899517
        rows.append(dict(frame_id=key,crc32=i,certificate=dict(tick=ts,loc_ok=True,loc_error=False,found=False)))
        samples.append(dict(id=key,tick=ts,wire=i,expected=dict(check),ms=0.))
        if not i%6:
            probes.append(dict(frame=key,fg=150,loc_error=False,mean_l=1010,mean_r=5060,clip_l=8,clip_r=2))
        p=struct.pack("<HI",0x4da5,key)+struct.pack("<IHHBB",0xcf803d40,1010,5060,8,2)
        p=coded(p+struct.pack("<IBB",150,129,193))
        body=check["crc"]<<64|50<<44|150<<24|15<<4|15
        q=coded(struct.pack("<HI",0x4ea5,key)+body.to_bytes(12,"little")+struct.pack("<HBB",epoch,96,209))
        records.extend(parser.push(p+q))
    args=(rows,samples,probes,records,dict(parser.counters),epoch)
    res=reconcile(*args)
    need(res["clean"] and res["matched"]==len(rows),"reconcile "+str(res["issues"]))
    cases=0
    for change in ("duplicate","miss","flag","epoch","largest","crc","components","hits","fg",
                   "tamper_c1","crc_error","unsampled","udp_bad","udp_found","luma","reorder"):
        a=deepcopy(args)
        f,s,o,b,c,e=a
        if change=="duplicate":b.append(b[-1])
        elif change=="miss":b.pop(41)
        elif change=="flag":b[3]["ok"]=False
        elif change=="tamper_c1":b[6]["fg_pixels"]=5
        elif change=="crc_error":c["crc_error"]=1
        elif change=="unsampled":s.pop(2)
        elif change=="udp_bad":f[16]["certificate"]["loc_ok"]=False
        elif change=="udp_found":f[15]["certificate"]["found"]=True
        elif change=="luma":o[9]["mean_r"]+=1
        elif change=="reorder":b[55],b[57]=b[57],b[55]
        else:b[7][change]+=1
        need(not reconcile(*a)["clean"],"missed fault "+change)
        cases+=1
    return len(rows),cases

def run():
    cv2.setNumThreads(1)
    n,neg=wire()
    sizes={}
    for q in rasters():
        t=time.perf_counter()
        a=topology(q)
        cost=1e3*(time.perf_counter()-t)
        need(a==compute(q),"SAUF mismatch")
        sizes.setdefault(str(q.shape),[]).append(cost)
    result=dict(synthetic=True,controller=sha(Path(__file__)),inputs=version(),malformed=neg,wire=n,
        shapes={k:dict(n=len(v),elapsed_ms=stats(v)) for k,v in sizes.items()})
    p=ARCHIVE/("region_test_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    save(p,result)
    print("PASS",n,neg,result["shapes"],p.name,flush=True)

if __name__=="__main__":run()
