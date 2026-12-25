"""Control experiment on complete compiled E93/E95 VGA outputs. No physical inputs.

Reconstruct the integer address of the correlation window from the wire
and check *every* pre-existing peak flag and refined code before reporting
eligibility. The only output is a bit mask per pixel, hashed in memory.
"""
from sector_predict import path,source,SETS,Path,get,store,sha,require,np,argparse,WORK,wire,time
import ctypes as C
import os,subprocess,tempfile,shutil,hashlib,re

NAMES=("native","confirmed","peak","rho90","global","paired","local","shape",
       "both","center_peak","either","contrast","interior","shape_core","peak_core","mean")
KERNEL=Path(__file__).with_name("contrast_probe.cpp")
DLL=WORK/"profiles"/("contrast_"+sha(KERNEL)[:16]+".dll")
STAMP=DLL.with_suffix(".sha256")
LOG=Path(__file__).resolve().parents[2]/"hardware/fpga_core/log2_q16_v5.v"
LIB=None


def setup():
    global LIB
    if LIB is not None:return
    require(os.name=="nt" and C.sizeof(C.c_void_p)==8,"x64")
    DLL.parent.mkdir(exist_ok=True,parents=True)
    if not DLL.exists():
        cc=Path("D:/computer/mingw64/bin/g++.exe")
        with tempfile.TemporaryDirectory(dir=DLL.parent) as td:
            p=Path(td)/DLL.name
            subprocess.run([cc if cc.exists() else shutil.which("g++"),"-O3","-std=c++17",
                "-Wall","-Wextra","-Werror","-static","-shared",
                "-Wl,--no-insert-timestamp",KERNEL,"-o",p],timeout=100,check=True)
            tag=sha(p)
            p.rename(DLL)
            with STAMP.open("x",encoding="ascii") as f:f.write(tag+"\n")
    require(DLL.resolve()==DLL and STAMP.resolve()==STAMP and
          STAMP.read_text("ascii").strip()==sha(DLL),"kernel mismatch")
    runs=np.rint(np.log2(1.+np.arange(257)/256.)*65536.).astype("i")
    rom=[int(x,16) for x in re.findall(r"rom_val = 25'h(\w+);",LOG.read_text("utf8"))]
    require(np.array_equal(rom,runs[:-1]+np.diff(runs)*65536),"log ROM drift")
    dll=C.CDLL(str(DLL))
    dll.coverage_v11.argtypes=[C.c_void_p]*7+[C.c_int]
    dll.coverage_v11.restype=C.c_int
    LIB=dll,runs


def signature():
    return {p.name:sha(p) for p in (Path(__file__),KERNEL,DLL,LOG,
           Path(__file__).with_name("sector_predict.py"),Path(wire.__file__))}


def probe(a):
    dll,rom=LIB
    out=np.empty((480,640),"u2")
    counts=np.zeros(7,"i")
    require(a.dtype==wire.DTYPE and a.shape==out.shape,"invalid format")
    values=[np.ascontiguousarray(a[k]) for k in ("left","right","disp_q","conf")]
    rc=dll.coverage_v11(*(v.ctypes.data for v in (*values,rom,out,counts)),out.size)
    require(rc==0 and counts[:4].sum()==np.count_nonzero(a["conf"]&64),"mask flags")
    return out,counts


def record(a):
    mask,n=probe(a)
    expect=(a["conf"]&0xc0)>>5
    valid=wire.reliable(a["disp_q"],a["conf"])
    require(not n[1:4].any() and np.array_equal(mask&7,np.where(valid,expect|1,0)),
            "correlation controls failed: "+str(n))
    return mask,dict(digest=hashlib.sha256(memoryview(mask)).hexdigest(),n=n.tolist())


def dest(key,tag):
    require(tag.isalnum(),"bad label")
    return path(key)/("contrast_"+tag+".json")


def run(key,tag):
    setup()
    target=dest(key,tag)
    require(not target.exists(),"refuse overwrite")
    pins=signature()
    n,m=SETS[key]
    entries=[]
    start=time.perf_counter()
    for k in range(n):
        g=path(key)/("group_%02d"%k)
        p=g/"summary.json"
        v=get(p)
        require(v["inputs"]["generated_in_memory"] and not v["inputs"]["physically_captured"]
                and v["k"]==k and len(v["frames"])==m,"not a development exposure")
        predictions=[]
        for row in v["frames"]:
            _,rec=record(source(g,row))
            predictions.append(dict(frame=row["seq"],pixel=row["hash"],**rec))
        entries.append(dict(source=sha(p),rows=predictions))
        if not (k+1)%4:print("PREDICTED",key,k+1,flush=True)
    require(pins==signature(),"changed inputs")
    pin=store(target,dict(code=pins,methods=NAMES,development=True,physical=False,groups=entries),True)
    print("SEALED",key,pin,round(time.perf_counter()-start,1),flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("label")
    cli.add_argument("series",nargs="+",choices=list(SETS))
    args=cli.parse_args()
    for s in args.series:run(s,args.label)
