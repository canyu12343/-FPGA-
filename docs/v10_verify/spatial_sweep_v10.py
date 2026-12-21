"""Generate all competing aperture predictions before reading any annotations."""
from spatial_inputs_v10 import (ROOT,SIM,Path,np,sha,require,folder,store,stamp,
                   cameras,transform,fingerprint,digest,sys)
import aperture_v10 as cost
import ctypes as C,time,json

class State(C.Structure):
    _fields_=[("length",C.c_uint32),("load",C.c_uint32),
              ("total",C.c_uint64),("free",C.c_uint64),("commit",C.c_uint64),
              ("available",C.c_uint64),("virtual",C.c_uint64),("remain",C.c_uint64),("ext",C.c_uint64)]

def headroom():
    if sys.platform!="win32":return
    while True:
        s=State()
        s.length=C.sizeof(s)
        require(C.windll.kernel32.GlobalMemoryStatusEx(C.byref(s)),"memory query")
        if s.free>440*1024**2 and s.available>1600*1024**2:return
        time.sleep(9.)

def pins():
    return dict(digest(),controller=sha(Path(__file__)),model=sha(Path(cost.__file__)),
                path=sha(Path(cost.prod._v5.__file__)),core=sha(Path(cost.prod.__file__)))

def run(tag):
    require(tag in ("pilot","vga","normal","hd"),"trial")
    scale=720 if tag=="hd" else 480
    lighting=("clean","dim") if tag!="normal" else ("mixed",)
    methods=cost.MODES if tag!="hd" else ("production","binomial")
    d=folder("spatial_"+stamp())
    d.mkdir()
    print(d.name,tag,flush=True)
    sources=pins()
    tests=cost.check()
    print("PASS independent checks",tests,flush=True)
    rows=[]
    start=time.perf_counter()
    for j,(key,src,l,r) in enumerate(cameras(scale)):
        if tag=="pilot" and j==2:break
        for light in lighting:
            a,b=transform(l,r,light,j)
            obs=dict(j=j,key=key,source=src,exposure=light,shape=a.shape,sensor=fingerprint(a,b),outputs={})
            for method in methods:
                headroom()
                t=time.perf_counter()
                q,c=cost.camera(a,b,method)
                elapsed=time.perf_counter()-t
                require(q.shape==c.shape==a.shape and q.dtype==np.uint16 and c.dtype==np.uint8 and
                        not np.any((q!=65535)&(q>=6144)),"Q6 format")
                file=d/f"{j:03d}_{light}_{method}.bin"
                with file.open("xb") as f:
                    f.write(q.astype("<u2",copy=False).tobytes())
                    f.write(c.tobytes())
                obs["outputs"][method]=dict(sha=sha(file),name=file.name,seconds=elapsed)
            require(obs["sensor"]==fingerprint(a,b),"mutated input")
            rows.append(obs)
            with (d/"rows.jsonl").open("a",encoding="utf8") as f:
                print(json.dumps(obs,sort_keys=True),file=f)
            if j<2 or len(rows)%10==0:print(len(rows),round(time.perf_counter()-start,2),flush=True)
    require(len(rows)==(2 if tag=="pilot" else 80)*len(lighting) and sources==pins(),"incomplete")
    index=dict(train_only=True,physical=False,tag=tag,scale=scale,lighting=lighting,methods=methods,
               sources=sources,tests=tests,rows=rows,ledger=sha(d/"rows.jsonl"))
    print("COMMIT",d.name,store(d/"index.json",index),flush=True)

if __name__=="__main__":run(sys.argv[1])

