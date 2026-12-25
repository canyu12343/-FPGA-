"""Independent SAUF labels, area, bounding box, coordinate sums and disparity.

The Verilated hardware sees only a threshold profile and Q codes. Synthetic
and fixed local consented slots are never mixed. Store aggregate comparisons
only. All sensor bytes remain in the authorized slot or anonymous RAM.
"""
from test_frontier_v10 import (ROOT,HERE,OUT,TMP,RTL,Path,stamp,sha,store,need,pack,winners,
                              oracle,sys,os,json,subprocess)
import re,csv,zlib,hashlib,struct,time
sys.path.insert(0,str(ROOT/"software/host_pc"))
from workstation_depth_v9 import cv2,np
cv2.setNumThreads(1)
L=ROOT/"hardware/fpga_core/frontier_locator_v10.v"
SHAPES=dict(vga=(640,480),hd=(1280,720),small=(37,23))
FB=1140122

def verify(name):
    m=re.fullmatch(r"frontier_(vga|hd|small)_\d{8}_\d{6}_\d{3}",name)
    need(m,"engine id")
    d=TMP/name
    w,h=SHAPES[m[1]]
    entries=list(csv.DictReader((d/"files.csv").read_text(encoding="utf-8-sig").splitlines()))
    files=[RTL,L,HERE/"frontier_pipe_v10.cpp",HERE/"build_frontier_v10.ps1"]
    hashes={Path(t["Path"]).name:t["Hash"].lower() for t in entries}
    need(d.resolve()==d and hashes=={k.name:sha(k) for k in files}
         and all(sha(d/"src"/f)==v for f,v in hashes.items()),"modified inputs")
    need((d/"flags.txt").read_text().splitlines()==["-GIMG_W="+str(w),"-GIMG_H="+str(h),
            "-GUSE_PLANE_SUB=1","-GFB_MM_Q4=1140122"],"wrong profile")
    p=d/"check.exe"
    need(p.resolve()==p and sha(p)==(d/"signed.txt").read_text().strip().lower(),"changed executable")
    return w,h,d,p,hashes

def label_stats(q,fg,cut):
    n,idx,stats,_=cv2.connectedComponentsWithStatsWithAlgorithm(
        fg.astype("u1"),4,cv2.CV_32S,cv2.CCL_WU)
    h,w=q.shape
    # SAUF numbers labels by first raster pixel. Compute an independent
    # first-pixel key to verify the contract on all ties entering the top 4.
    ids=np.flatnonzero(stats[1:,4]>=cut)+1
    if len(ids)==0:return n-1,[]
    first=np.full(n,w*h,dtype=np.int32)
    flat=idx.ravel()
    np.minimum.at(first,flat,np.arange(w*h,dtype=np.int32))
    ids=ids[np.lexsort((first[ids],-stats[ids,4]))[:4]]
    sy,sx=np.divmod(np.arange(w*h,dtype=np.int32),w)
    sums=[np.bincount(flat,weights=v,minlength=n).astype('int64') for v in (sx,sy,q.ravel())]
    groups=[]
    for j in ids:
        x,y,a,b,size=map(int,stats[j])
        groups.append((int(first[j]%w),x,y,x+a-1,y+b-1,size,*(int(t[j]) for t in sums)))
    return n-1,groups

def checksum(g):
    return zlib.crc32(sum(pack(t)<<(180*i) for i,t in enumerate(g)).to_bytes(90,"little"))

def mask(q,opt=0,lo=64,hi=6080,a=0,b=0,c=0,margin=0):
    if opt&1:
        y,x=np.mgrid[:q.shape[0],:q.shape[1]]
        plane=(x*a+y*b+c+2048).astype("i4")>>12
        lo=np.clip(plane+margin,0,65534)
    return (q!=65535)&(q>=lo)&(q<=hi)

def metric(g,old=None):
    _,x,y,u,v,n,sx,sy,sd=g
    z=FB*n//sd
    def route(d,fx=586):
        t=abs(d)*z//fx
        return -t if d<0 else t
    xyz=route(sx//n-320),route(sy//n-240),z
    if old:xyz=tuple((3*prev+cur)//4 for prev,cur in zip(old[-3:],xyz))
    return (x,y,u,v,n,*xyz)

def fixtures(w,h):
    y,x=np.mgrid[:h,:w]
    rng=np.random.default_rng(227744)
    zeros=np.zeros((h,w),dtype="u2")
    def make(fg):
        return np.where(fg,rng.integers(64,6081,size=(h,w),dtype="u2"),np.uint16(65535))
    yield "checkerboard",make((x+y)%2==0),dict(cut=1)
    yield "saturated_sum",np.full_like(zeros,65534),dict(hi=65534,cut=1)
    yield "one_line",make(y==h-1),dict(opt=6,cut=1)
    yield "arches",make((x%2==0)|(y%2==1)),dict(opt=2,cut=1)
    yield "wrap_dependency",make((x==0)|(x==w-1)|(y%2==0)),dict(opt=20)
    yield "end",make((x==w-1)&(y==h-1)),dict(cut=1)
    yield "empty",zeros.copy(),dict()
    yield "bridge_and_ties",make(((x%11)<10)&(y%7!=0)),dict(cut=1)
    yield "reject_eol",make(y%2==1),dict(opt=10)
    yield "resume_iir",make((x%11<10)&(y%7!=0)),dict(opt=18)
    yield "zero_depth",zeros.copy(),dict(lo=0,cut=1)
    yield "full_small_codes",np.ones_like(zeros),dict(lo=1,cut=1)
    yield "slanted",make((x+y)%7!=0),dict(opt=21,margin=40,a=-7*4096,b=9*4096,c=1100*4096)
    yield "step",make((x%7==0)|(y%79==0)),dict(opt=1,a=12*4096,b=-5*4096,c=-800*4096,margin=9)
    for j in range(190 if w<100 else 3):
        yield "noise_"+str(j),make(rng.random((h,w))<rng.uniform(.12,.96)),dict(
            opt=(0,2,18,4,21)[j%5],cut=int(rng.integers(0,32)),
            a=-7*4096,b=3*4096,margin=45,c=2300*4096)

def desk(slot):
    from desk_session import frames
    need(slot=="a","use existing bounded capture only")
    for j,v in enumerate(frames(slot)):
        yield "local_"+str(j),np.ascontiguousarray(v["disp_q"]),{}

def evaluate(name,private=False):
    w,h,d,p,hashes=verify(name)
    need(not private or (w,h)==(640,480),"bad profile")
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    results=[]
    start=time.perf_counter()
    prior=[]
    with subprocess.Popen([p],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                          env=env,cwd=d) as process:
        try:
            it=desk("a") if private else fixtures(w,h)
            for j,(tag,q,params) in enumerate(it):
                need(q.shape==(h,w) and q.dtype==np.uint16,"raster")
                cfg=dict(opt=0,cut=16,lo=64,hi=6080,a=0,b=0,c=0,margin=0)
                cfg.update(params)
                opt,cut,lo,hi,a,b,c,margin=cfg.values()
                header=struct.pack("<6I3iI",0x43563130,w,h,opt,lo+(hi<<16),cut+(margin<<16),a,b,c,514+j)
                process.stdin.write(header+q.tobytes())
                process.stdin.flush()
                fg=mask(q,opt,lo,hi,a,b,c,margin)
                count,ranks=label_stats(q,fg,cut)
                if w*h<2000:
                    full=oracle(w,h,fg.ravel().tolist(),q.ravel().tolist())
                    need(count==len(full) and ranks==winners(full,cut),"independent oracle")
                failed=bool(opt&8) or any(t[-1]==0 for t in ranks)
                observed=process.stdout.readline().decode("ascii").strip().split()
                need(len(observed)==40 and observed[0]=="RESULT","terminal")
                seq,latency,pop,n,crc,flags,hits,*data=map(int,observed[1:])
                gold=[] if failed else [metric(g,prior[k] if k<len(prior) and opt&2 else None) for k,g in enumerate(ranks)]
                decoded=[tuple(data[i:i+8]) for i in range(0,32,8)]
                expected=gold+[(0,)*8]*(4-len(gold))
                expected_crc=0 if failed else checksum(ranks)
                checks=dict(order=seq==j,latency=w+8<=latency<=w+1240,population=pop==int(fg.sum()),
                     components=n==(0 if failed else count),crc=crc==expected_crc,error=flags==(8 if failed else 0),
                     valid=hits==(1<<len(gold))-1,xyz_box_area=decoded==expected)
                if not all(checks.values()):
                    if not private:print(tag,observed[:8],count,expected_crc,decoded,expected)
                    raise ValueError("compare "+tag+" "+str(checks))
                if not failed:prior=gold
                results.append(dict(case=tag,population=pop,components=count,crc=crc,
                    invalid=failed,latency=latency,passed=True))
                if j%20==0 or w>=640:print(tag,"PASS",pop,count,latency,flush=True)
            process.stdin.close()
            need(process.stdout.read().strip()==b"DRAINED","trailer")
            need(process.wait(timeout=10)==0,"simulator")
        except BaseException:
            process.kill()
            process.wait()
            raise
    verify(name)
    if private:
        from desk_session import CAMA,BOX
        need(len(results)==8,"private count")
        ref=sha(CAMA/"a"/"manifest.json")
        folder=BOX
    else:
        ref=None
        folder=OUT
    dst=folder/("frontier_exact_"+stamp()+".json")
    store(dst,dict(synthetic=not private,private=private,hardware=False,slot=ref,width=w,height=h,
                   engine=name,binary=sha(p),entry=sha(Path(__file__)),sources=hashes,
                   oracle=sha(HERE/"test_frontier_v10.py"),frames=results,elapsed=time.perf_counter()-start))
    print("PASS",dst.name,sha(dst),flush=True)
if __name__=="__main__":
    need(sys.argv[2:] in ([],["--desk-a"]),"bad args")
    evaluate(sys.argv[1],len(sys.argv)==3)
