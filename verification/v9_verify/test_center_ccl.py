"""CCL differential verification with a 4-neighbour oracle and collision poisoning.

The reference uses the frozen RTL. The derived candidate never replaces it in place.
No capture, development or evaluation frames are necessary.
"""
from test_center_xyz import (Path,ROOT,SIM,OUT,RTL,IVER,VVP,launch,digest,project,
    legacy,params,check,save,read,CASES,argparse,re,datetime)
from derive_center import CCL,write_new,convert,integer_header
import random
HERE=Path(__file__).resolve()
TB=HERE.with_name("tb_center_ccl_v9.sv")
CAM=("512","512","48","16","32",6)
TESTS=dict(nominal=(96,32,CAM,False),camera=(336,252,CASES["vga"],False),
           fractional=(96,32,("512.173","501.731","48.4","15.91","30.397",6),False),
           q4=(96,32,("512","512","48","16","30",4),False),mismatch=(96,32,CAM,True))


def stream(w,h,tag):
    def rect(x,y,s,t,d=321):
        return {(i,j):d for j in range(y,y+t) for i in range(x,x+s)}
    if tag=="camera":
        a=rect(316,237,11,9,380)
        a.pop((322,242))
        yield "near_axis",a,1,0,0
        return
    a=rect(7,2,6,7,355)
    b=rect(35,6,7,8,521)
    yield "single",a,1,0,0
    if tag=="mismatch":return
    yield "smooth",b,1,1,1
    yield "empty",{},1,1,0
    yield "reacquire",a,1,1,0
    yield "bigger_than_min",b,56,0,1
    yield "below_min",b,57,0,0
    yield "corners",rect(0,0,5,2)|rect(w-1,h-1,1,1,512)|rect(0,h-3,1,3,700)|rect(w-2,0,2,2,180),1,0,1
    # Different areas, including diagonal adjacency and one interior hole.
    top=rect(8,4,7,5)|rect(15,9,2,4,403)|rect(41,8,9,7,802)|rect(25,0,3,2)|rect(5,21,18,1)|rect(0,20,1,1)
    top.pop((10,6))
    yield "rank",top,1,0,0
    eq=rect(1,1,75,1)|rect(12,4,44,2,650)
    for x in range(1,76,2):eq.update(rect(x,0,1,1,200+x))
    for x in range(12,56,3):eq.update(rect(x,3,1,1,300-x))
    yield "bridges",eq,1,0,1
    yield "long",rect(0,0,w,h,6143),1,0,0
    yield "over255",{(x,y):1156 for y in range(0,h,2) for x in range(0,w,2)},1,0,0
    yield "recovered",a,1,0,0
    yield "zero_q_last",a|rect(90,23,3,3,0),1,0,1
    yield "after_fault",b,1,1,1
    for n in range(14):
        d={}
        sizes=[(2,2),(3,5),(7,7),(4,5),(5,1),(8,10),(6,6),(14,9)]
        rng=random.Random(32002+n)
        rng.shuffle(sizes)
        for k,(m,l) in enumerate(sizes):
            x,y=(k%4)*24+rng.randrange(24-m+1),(k//4)*16+rng.randrange(16-l+1)
            d.update({p:rng.randint(64,6080) for p in rect(x,y,m,l)})
        yield f"random{n}",d,1+n,0,n%2


def pixels(seq,w,h):
    rng=random.Random(418440)
    for name,m,minimum,iir,gap in seq:
        yield minimum+(iir<<16)
        check(all(0<=x<w and 0<=y<h for x,y in m),name+" range")
        for y in range(h):
            for x in range(w):
                # Nonforeground Q6 data as well as invalid sentinels flagged foreground.
                default=0x1ffff if (x+y)%2==0 else 271
                q=m.get((x,y))
                a=default if q is None else 65536+q
                yield a+((rng.randrange(5) if gap and rng.random()<.17 else 0)<<17)


def components(m,minimum):
    left=set(m)
    result=[]
    while left:
        work=[left.pop()]
        for x,y in work:
            for p in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if p in left:
                    left.remove(p)
                    work.append(p)
        if len(work)<minimum:continue
        u,v=zip(*work)
        result.append(([len(work),min(u),min(v),max(u),max(v)],(len(work),sum(u),sum(v),sum(m[p] for p in work))))
    result.sort(key=lambda item:-item[0][0])
    check(len({z[0][0] for z in result})==len(result),"ambiguous order")
    return result[:4]


def examine(run,seq,camera,bad):
    frames={};rows={};hits=None;ended=False
    for line in (run/"simulate.log").read_text().splitlines():
        if line.startswith("F "):
            f,g,delay,invalid,flags,mask,count=map(int,line.split()[1:])
            check((f,g) not in frames and delay>0,"pulse")
            frames[f,g]=dict(latency=delay,invalid=invalid,flags=flags,mask=mask,n=count)
        elif line.startswith("R "):
            f,g,k,*xyz=map(int,line.split()[1:])
            check((f,g,k) not in rows,"duplicate slot")
            rows[f,g,k]=xyz
        elif line.startswith("H "):hits=list(map(int,line.split()[1:]))
        elif line.startswith("OK "):ended=int(line.split()[-1])==len(seq)
    check(ended and len(frames)==2*len(seq) and hits is not None,"incomplete")
    prev=[[],[]]
    table={}
    for f,(name,m,minimum,iir,gap) in enumerate(seq):
        c=[] if name=="over255" else components(m,minimum)
        table[name]=[]
        for g in range(2):
            record=frames[f,g]
            err=1 if name=="over255" else 8 if g and (bad or name=="zero_q_last") else 0
            coords=[]
            errtag=f"{name} g{g} {record}"
            check(record["n"]==len(m) and record["invalid"]==int(bool(err)) and
                  record["flags"]==err and record["mask"]==(0 if err else (1<<len(c))-1),errtag)
            if not err:
                for k,(info,mom) in enumerate(c):
                    a=rows.pop((f,g,k))
                    check(a[:5]==info,errtag+f" bbox {k} got {a[:5]} expect {info}")
                    if not g and not mom[3]:
                        # Invalid depth in the old arithmetic has no meaningful value.
                        coords.append(a[5:])
                        continue
                    v=legacy(mom,camera) if not g else project(mom,params(camera))[1:]
                    if iir and k<len(prev[g]):v=[(3*s+t)//4 for s,t in zip(prev[g][k],v)]
                    # Frozen implementation holds the prior history across an empty frame.
                    check(a[5:]==list(v),errtag+f" xyz {k} got {a[5:]} expected {list(v)}")
                    coords.append(a[5:])
                if coords or g:prev[g]=coords
            table[name].append(dict(record,coords=coords))
    check(not rows,"extra coordinates")
    return dict(hits=hits,frames=table)


def run(folder,create):
    check(folder.resolve().parent==SIM and re.fullmatch(r"center_ccl_\d{8}_\d{6}_\d{6}",folder.name),"folder")
    def hashes():
        return {str(p.relative_to(ROOT)):digest(p) for p in (
            HERE,HERE.with_name("test_center_xyz.py"),HERE.with_name("derive_center.py"),CCL,RTL,TB)}
    pins=hashes()
    results={}
    for key,(w,h,camera,mismatch) in TESTS.items():
        part=folder/key
        seq=list(stream(w,h,key))
        pix=part/"pixels.txt"
        uut=part/"new.v"
        text="".join(f"{x:08x}\n" for x in pixels(seq,w,h))
        header=integer_header(camera)
        header["FB_MM_Q4"]+=int(mismatch)
        if create:
            part.mkdir()
            write_new(uut,camera,module="exact_ccl",poison=True)
            with pix.open("x",newline="\n") as o:o.write(text)
            launch(part,TB.stem,dict(header,W=w,H=h,NF=len(seq)),[TB,CCL,uut,RTL])
        check(text==pix.read_text() and uut.read_text()==convert(camera,module="exact_ccl",poison=True),"fixture")
        audit=examine(part,seq,camera,mismatch)
        files={p.name:digest(p) for p in (pix,uut,part/"compile.log",part/"simulate.log",part/"test.vvp")}
        results[key]=dict(audit,files=files)
        print(key,len(audit["frames"]),audit["hits"],flush=True)
    check(pins==hashes(),"changed during test")
    return dict(physical=False,sources=pins,simulator=[digest(IVER),digest(VVP)],results=results)
def main():
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    a=p.parse_args()
    if a.check:
        target=a.check.resolve()
        check(target.parent==OUT,"receipt")
        check(read(target)==run(SIM/target.stem,False),"changed receipt")
    else:
        d=SIM/("center_ccl_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        d.mkdir()
        print(d,flush=True)
        target=OUT/(d.name+".json")
        save(target,run(d,True))
    print("PASS",target,digest(target))


if __name__=="__main__":main()

