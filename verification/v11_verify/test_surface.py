"""Independent current-frame equivalence, failures included. Never store images."""
from live_binding import (Path,WORK,RESULTS,np,cv2,get,store,sha,stamp,current,live,time,stats,require,Counter)
from geometry_v11 import anchored,measure as m,face_native as native
from geometry_v10 import box_native_v10 as reference
from range_predict import identity,folder,restore
from pitch_stream import context
from udp_contest_v9 import DTYPE
from argparse import ArgumentParser
import zlib

def compare(f,geom,index):
    geom.identity(f)
    prop=m.describe(f)["hw"]
    t=time.perf_counter()
    c=m.camera(geom)
    def cpu():return native.localize(f["raw"],c,prop)
    def py():return anchored.localize(m.planes(f),c,prop)
    out={}
    for fun in ((cpu,py) if index%2 else (py,cpu)):
        start=time.perf_counter()
        out[fun.__name__]=(fun(),(time.perf_counter()-start)*1000)
    a,ta=out["cpu"]
    b,tb=out["py"]
    require(a["box"] is None and b["box"] is None,"unexpected volume")
    row=dict(identity=m.identity(f),cpu_ms=ta,python_ms=tb,native=a["reason"],reference=b["reason"],
             match=bool(a["surface"]["found"]==b["surface"]["found"]),proposed=bool(prop))
    if row["match"] and a.get("plane"):
        def maximum(source,keys):
            return max(float(np.max(abs(np.subtract(a[source][k],b[source][k])))) for k in keys)
        row.update(xyz_mm=maximum("surface",("xyz",)),uv=maximum("surface",("uv",)),
                   corner_mm=maximum("plane",("corners","observed")),projection_px=maximum("plane",("left","right")),
                   same_support=a["plane"]["n"]==b["plane"]["n"],
                   coverage=maximum("plane",("coverage","inlier_fraction")))
    return row


def analytic(tag):
    valid=tag.startswith("Pitch")
    profile=context if valid else identity
    base=folder(tag)
    _,_,geom,_,_,key=profile(get(base/"group_00"/"summary.json")["inputs"]["key"])
    require(key["generated_in_memory"] and not key["physically_captured"],"synthetic only")
    for i in range(6 if valid else 8):
        p=base/("group_%02d"%i)
        a=get(p/"summary.json")
        require(a["inputs"]==key and len(a["frames"])==10,"bad group")
        for row in a["frames"]:yield restore(p,row,geom),geom


def physical(count):
    binding,geom,grid=current()
    with live(geom,grid,tap=True) as rx:
        for i in range(count):
            limit=time.perf_counter()+2.
            while not rx.dec.fifo:
                require(not rx.closed and time.perf_counter()<limit,"no validated frame")
                time.sleep(.001)
            f=rx.dec.fifo.pop()
            rx.dec.fifo.clear()
            rx.drain()
            yield f,geom
        require(not rx.failure,"UDP error")


def provenance():
    files=[Path(__file__),native.HERE,native.SOURCE,native.MODULE,reference.MODULE,
           *[Path(v.__file__) for v in (m,anchored,anchored.p,anchored.visible)]]
    return {p.name:sha(p) for p in files}


def audit(name,frames,is_live):
    p=(RESULTS if is_live else WORK)/("surface_test_"+stamp()+".json")
    code=provenance()
    rows=[compare(f,cam,i) for i,(f,cam) in enumerate(frames)]
    tests=Counter((r["native"],r["reference"]) for r in rows)
    stages={k:stats([r[k] for r in rows if k in r and r["proposed"]])
            for k in ("cpu_ms","python_ms","xyz_mm","uv","projection_px","corner_mm","coverage")}
    count=dict(n=len(rows),offered=sum(r["proposed"] for r in rows),
        valid=sum("xyz_mm" in r for r in rows),disagreement=sum(not r["match"] for r in rows),
        support_mismatch=sum(not r.get("same_support",True) for r in rows))
    require(provenance()==code,"source drift")
    print(p.name,store(p,dict(series=name,physical=is_live,known_labels=False,code=code,records=rows,
                               summary=count,timing=stages),True))
    print(name,count,stages)
    print(tests)
    require(count["disagreement"]==0 and count["support_mismatch"]==0,"decisions changed")
    for k in ("xyz_mm","projection_px","corner_mm","uv"):
        require(not stages[k] or stages[k]["max"]<.02,"inconsistent geometry")


def controls():
    cam=dict(zip(m.PARAMS,(640.,640.,320.,240.,30.,0.)))
    box=dict(x0=235,y0=170,x1=394,y1=299,z_mm=800)
    a=np.zeros((480,640),DTYPE)
    a["conf"]=130
    a["disp_q"]=768
    a["disp_q"][170:300,235:395]=1536
    for k,t in zip(("left","right"),(0,-24)):
        a[k]=100
        a[k][170:300,235+t:395+t]=200
    arr=a.tobytes()
    before=zlib.crc32(arr)
    require(not native.localize(arr,cam,None)["surface"]["found"],"no ROI")
    require(native.localize(arr,cam,box)["surface"]["found"],"missing plane")
    require(zlib.crc32(arr)==before,"modified pixels")
    for trial in (dict(x0=-1),dict(x1=640),dict(y1=480),dict(z_mm=0),dict(x1=234),dict(z_mm=10**14)):
        require(not native.localize(arr,cam,dict(box,**trial))["surface"]["found"],"bad bound")
    for b in (arr[:-1],arr+b"0"):
        require(not native.localize(b,cam,box)["surface"]["found"],"bad size")
    for k,v in (("conf",0),("conf",18),("disp_q",0),("disp_q",1536),("right",5),("left",12)):
        b=a.copy()
        b[k]=v
        require(not native.localize(b.tobytes(),cam,box)["surface"]["found"],"invalid geometry")
    print("PASS input bounds, print, occlusion, no ROI, eye agreement, no depth or payload modifications")


if __name__=="__main__":
    p=ArgumentParser()
    p.add_argument("--analytic",nargs="+")
    p.add_argument("--physical",type=int)
    p.add_argument("--build",action="store_true")
    a=p.parse_args()
    if a.build:native.build()
    require(native.attach() and reference.attach(),"attach")
    controls()
    for tag in a.analytic or ():audit(tag,analytic(tag),False)
    if a.physical:
        require(not a.analytic and 1<=a.physical<=1200,"physical session")
        audit("live",physical(a.physical),True)
