"""No video capture. Reference occupancy audit for an authorized local desk slot.

Only derived masks go over an anonymous pipe to the RTL. All pixel values stay
in memory. The receipt contains aggregate counts, no rasters or measurements.
"""
from desk_session import frames,BOX,CAMA,ROOT,Path,sys,np,need,digest,json
from lab_wire import OSS,BASE,datetime,sha
from test_camera_v10 import ANCHOR
import tempfile,subprocess,os,re

def topology(f):
    q=f["disp_q"]
    fg=(q>=64)&(q<=6080)
    # A run touching nothing from above at its first pixel allocates a
    # provisional label. A later bridge only creates a union operation.
    begins=fg.copy()
    begins[:,1:]&=~fg[:,:-1]
    alloc=begins.copy()
    alloc[1:]&=~fg[:-1]
    a=np.flatnonzero(alloc)
    cert=f["certificate"]
    r=dict(pixels=int(fg.sum()),runs=int(begins.sum()),allocations=len(a),
           first_excess_row=int(a[255]//640) if len(a)>255 else None,
           board_error=bool(cert["loc_error"]),board_usable=bool(cert["loc_ok"]))
    binary=np.packbits(fg[:,::-1],axis=1,bitorder="big")
    return r,b"".join(row.tobytes().hex().encode()+b"\n" for row in binary)

def run(slot):
    src=BASE/ANCHOR/"src"
    rtl=src/"ccl_3d_locator.v"
    need(sha(rtl)==sha(ROOT/"hardware/fpga_core"/rtl.name),"stale locator")
    rows=[]
    masks=[]
    for f in frames(slot):
        r,data=topology(f)
        rows.append(r);masks.append(data)
    tb=Path(__file__).with_name("tb_mask_v10.sv")
    env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
    with tempfile.TemporaryDirectory(dir=ROOT/".sim_out/v10") as folder:
        subprocess.run([OSS/"iverilog.exe","-g2012","-o","mask.vvp","-s",tb.stem,tb,rtl],
            cwd=folder,env=env,check=True,timeout=60)
        p=subprocess.run([OSS/"vvp.exe","mask.vvp"],input=b"".join(masks),
            cwd=folder,env=env,stdout=subprocess.PIPE,timeout=600)
        result=p.stdout.decode("ascii")
        if p.returncode:
            print("VVP",p.returncode,re.findall(r"(?:invalid output[ 0-9x]+|missing occupancy line|MASK[ 0-9x]+)", result))
        need(not p.returncode and "PASS occupancy" in result and "FATAL" not in result,
             "RTL failed, no output stored")
    counters=[x.split()[1:] for x in result.splitlines() if x.startswith("MASK ")]
    need(len(counters)==len(rows)==8,"counts")
    for idx,(r,t) in enumerate(zip(rows,counters)):
        k,n,flags,usable,labels,lat=map(int,t)
        need(k==idx and n==r["pixels"] and bool(flags&1)==(r["allocations"]>255),"input mismatch")
        r.update(bench_flags=flags,bench_labels=labels,bench_usable=bool(usable),
                 error_agrees=bool(flags)==r["board_error"],bench_drain_cycles=lat)
    rec=dict(slot=slot,private=True,sim_clock_gaps=7,metric=False,
             manifest=sha(CAMA/slot/"manifest.json"),inputs={p.name:sha(p) for p in [tb,rtl,Path(__file__)]},
             rows=rows)
    out=BOX/("mask_"+slot+"_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    with out.open("x",encoding="utf8") as f:json.dump(rec,f,sort_keys=True,indent=2)
    print(out.name,sha(out))
    print("flags",[x["bench_flags"] for x in rows],"agree",sum(r["error_agrees"] for r in rows),
          "allocations",[x["allocations"] for x in rows],"first row",[x["first_excess_row"] for x in rows])

if __name__=="__main__":
    need(len(sys.argv)==2 and sys.argv[1] in ("a","b","c"),"desk slot")
    run(sys.argv[1])
