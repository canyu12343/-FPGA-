"""Verilate the real plane gate, tile votes and CCL. Cross-check every token."""
from train_io import Path,SIM,ROOT,OUT,store,require,get,sha,stamp,np,cv2,sys
from geometry_v10.tile_gate import configure,evidence
import csv,re,subprocess,struct,hashlib,os
HEADER=struct.Struct("<16I")
RESULT=struct.Struct("<32I")
FIELDS=("a","b","c","minimum","floor","margin","middle","width")

def source():
    deps=[Path(__file__),ROOT/"software/host_pc/geometry_v10/tile_gate.py",
          ROOT/"software/host_pc/geometry_v10/plane_commands.py",ROOT/"software/host_pc/observation_map_v9.py"]
    return {p.name:sha(p) for p in deps}

def build(name):
    require(re.fullmatch(r"tiles_\d{8}_\d{6}_\d{3}",name),"unknown target")
    d=SIM/name
    require((d/"status.txt").read_text().strip()=="PASS","incomplete compile")
    bound={}
    for n in ("inputs","binary"):
        with (d/(n+".csv")).open(newline="",encoding="utf-8-sig") as f:
            for r in csv.DictReader(f):
                p=Path(r["Path"])
                test=sha(p)
                require(test==r["Hash"].lower() and p.resolve().is_relative_to(d.resolve()),"stale compile")
                if p.name!="run.exe":
                    f0=ROOT/"hardware/fpga_core"/p.name if p.suffix==".v" and not p.name.startswith("tb_") else Path(__file__).with_name(p.name)
                    require(sha(f0)==test,"stale source "+str(f0))
                bound[p.name]=test
    require(set(bound)==set(("run.exe","ccl_3d_locator.v","plane_gate_v5.v","tile_votes_v10.v","tile_regions_v10.v",
                    "tile_search_v10.v","tb_tile_search_v10.v","sim_tiles_v10.cpp","build_tiles.ps1")),"wrong files")
    flags=(d/"flags.txt").read_text().splitlines() if (d/"flags.txt").exists() else []
    require(flags in ([],["-GW=640","-GH=480"]),"incorrect target")
    return d,bound,((480,640) if flags else (720,1280))

def labels(mask):
    top=mask.copy()
    top[1:]&=~mask[:-1]
    top[:,1:]&=~mask[:,:-1]
    slots=int(np.count_nonzero(top))
    n,cc,stats,_=cv2.connectedComponentsWithStats(mask.astype("u1"),connectivity=4)
    windows=[]
    for j in np.argsort(-stats[1:,4],kind="stable")+1:
        x,y,w,h,area=map(int,stats[j])
        if area<4:break
        windows.append((8*x,8*y,8*(x+w)-1,8*(y+h)-1,area))
    return slots,windows

class Model:
    def __init__(self,name):
        d,self.files,self.shape=build(name)
        self.name=name
        self.seq=0
        self.run=subprocess.Popen([str(d/"run.exe")],cwd=d,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
              creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
    def __enter__(self):return self
    def __exit__(self,typ,val,tb):
        self.run.stdin.close()
        status=self.run.wait(timeout=20)
        if not typ:require(status==0 and build(self.name)[1]==self.files,"simulator failed")
    def read(self,n):
        data=self.run.stdout.read(n)
        if len(data)!=n:raise ValueError("short response, simulator status "+str(self.run.poll()))
        return data
    def frame(self,l,q,c,cfg,gap=0,enabled=True,corrupt=0,abort=0,reset=False):
        require(l.shape==q.shape==c.shape==self.shape and q.dtype=="<u2" and c.dtype==l.dtype=="u1","wrong planes")
        self.seq+=1
        i=self.seq
        frame=0x10000000+i
        reg=[q.size,frame,0x3000+i,gap,int(enabled),*[int(cfg[k])&0xffffffff for k in FIELDS],corrupt,abort,int(reset)]
        buf=HEADER.pack(*reg)+q.tobytes()+c.tobytes()+l.tobytes()
        pipe=self.run.stdin
        pipe.write(buf)
        pipe.flush()
        data=self.read(RESULT.size)
        r=RESULT.unpack(data)
        require(r[0]==frame and r[1]==bool(abort),"wrong frame")
        base=dict(i=i,input=hashlib.sha256(buf).hexdigest(),gap=gap,abort=abort)
        if abort:return base
        t=q.size//64
        body=self.read(3*t)
        h,w=(v//8 for v in l.shape)
        mean=np.frombuffer(body,"<u2",count=t).reshape(h,w)
        flag=np.frombuffer(body,"u1",count=t,offset=2*t).reshape(h,w)
        info=dict(base,output=hashlib.sha256(data+body).hexdigest(),cycles=r[2],drain=r[3],
                  errors=r[4],occupied=r[6],window_count=r[5].bit_count(),pixels=r[7],tiles=t)
        require(r[7]==q.size and r[6]==int(flag.sum()),"incomplete monitor")
        windows=[tuple(r[8+5*k:13+5*k]) for k in range(4)]
        take=r[5].bit_count()
        require(r[5]==(1<<take)-1 and not any(any(v) for v in windows[take:]),"stale hints")
        if corrupt or not enabled:
            require(r[4]&16 and not r[5] and (corrupt or not flag.any()),"expected denial")
            return info
        pred=evidence(l,q,c,cfg)
        n=pred["count"]
        value=(pred["total"]+n//2)//np.maximum(n,1)
        value[n<16]=65535
        want=np.full_like(mean,65535)
        want[2:,2:]=value[1:-1,1:-1]
        hit=np.zeros_like(flag)
        hit[2:,2:]=pred["mask"][1:-1,1:-1]
        for tag,a,b in (("q",mean,want),("fg",flag,hit)):
            if not np.array_equal(a,b):
                y,x=np.argwhere(a!=b)[0]
                raise ValueError(f"frame {i} {tag} mismatches {(a!=b).sum()} first {x},{y} observed {a[y,x]} expected {b[y,x]}")
        slots,expected=labels(pred["mask"])
        info["labels"]=slots
        if slots>255:
            require(r[4]&1 and not take,"overflow not rejected")
            return info
        require(not r[4],"unexpected frame rejection")
        keep=windows[:take]
        require([p[4] for p in keep]==[p[4] for p in expected[:4]] and len(set(keep))==len(keep)
                and set(keep).issubset(expected),f"CCL mismatch {i} {keep} vs {expected[:5]}")
        return dict(info,hints=[dict(box=list(p[:4]),tiles=p[4]) for p in keep])

def stress(name):
    results=[]
    with Model(name) as model:
        h,w=model.shape
        rng=np.random.default_rng(441080)
        rows,cols=np.indices((h,w),dtype="i")
        cfg=dict(a=0,b=0,c=512<<16,minimum=180,floor=120,margin=9,middle=128,width=9)
        c=np.full((h,w),2,"u1")
        def check(l,q,**kw):
            v=model.frame(l,q,c,cfg,**kw)
            results.append(v)
            return v
        # Establish all 64 codes of tile phase, then expose uninitialised rows
        # with a flat image. Both signs of the appearance and relief are used.
        l=np.full_like(c,245)
        q=np.full((h,w),6143,"<u2")
        base=check(l,q)
        require(base["window_count"]==1 and base["occupied"]==(w//8-2)*(h//8-2),"saturated maximum")
        for n in (1,7,w*7+6,w*h-1):
            check(l,q,abort=n,gap=458)
            flat=check(l,np.full_like(q,512))
            require(not flat["occupied"],"stale row")
        check(l,q,enabled=False)
        check(l,q,corrupt=w+3,gap=101)
        require(check(l,q,gap=98765)["hints"]==base["hints"],"stall drift")
        # Deliberately overwhelm the tag allocator. Dark islands on bright
        # background. Full coverage of the terminal tile is checked above.
        sparse=((rows//8)%4==1)&((cols//8)%4==1)
        sc=np.where(sparse,6143,512).astype('<u2')
        islands=check(np.zeros_like(l),sc)
        require(islands["errors"]&1 and not islands["window_count"],"missing overflow case")
        require(check(l,q)["hints"]==base["hints"],"recovery after overflow")
        for j in range(11):
            l=rng.integers(0,256,(h,w),dtype='u1')
            c=rng.choice(np.array([2,2,2,239,111,18,0],dtype='u1'),(h,w))
            cfg.update(middle=int(rng.integers(1,255)),width=[9,20,255,125,32][j%5],margin=5+j,
                       a=int(rng.integers(-9000,9000)),b=int(rng.integers(10000,95000)),c=int(rng.integers(-50,760))<<16)
            z=rng.integers(350,1600,size=(h,w),dtype="<u2")
            z[::7,::8]=65535
            z[::9,1::8]=6144
            check(l,z,gap=581+j)
        r=dict(name=name,sources=source(),build=model.files,frames=results,shape=model.shape)
    f=OUT/(name+"_stress.json")
    print(f,store(f,r,True),"PASS",len(results),base,islands["labels"],flush=True)

if __name__=="__main__":
    for key in sys.argv[1:]:stress(key)
