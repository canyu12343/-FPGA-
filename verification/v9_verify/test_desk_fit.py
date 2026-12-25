"""Plane-fit RTL against the integer reference. No photographed or blind images."""
from test_center_xyz import ROOT,SIM,OUT,Path,digest,launch,check,save,read,argparse,datetime,re,IVER,VVP
import os,sys
for key in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS","MKL_NUM_THREADS"):os.environ[key]="1"
sys.path.insert(0,str(ROOT/"software/host_pc"))
from support_hw import layout,np,fit
HERE=Path(__file__).resolve()
TB=HERE.with_name("tb_desk_fit_v9.sv")
RTL=ROOT/"hardware/fpga_core/desk_fit_v9.v"


def observations():
    x,y,_=layout()
    yield 700+y*4
    yield y*2+300
    for v in (0,1,127,128,1000,6080):yield x*0+v
    rng=np.random.default_rng(48209)
    for i in range(176):
        dx=int(rng.integers(-128,128))
        dy=int(rng.integers(145,3800))
        offset=int(rng.integers(-1350,1300))
        v=(x*dx+y*dy+128)//256+offset+rng.integers(-(i%4),5,len(x))
        v[(v<128)|(v>6080)]=0
        if i%3:v[rng.choice(48,i%14,replace=False)]=rng.integers(0,6081)
        if i%5==0:v[:14]=0
        yield v
    for i in range(16):yield rng.integers(0,6081,48)


def run(folder,write):
    check(folder.resolve().parent==SIM and re.fullmatch(r"desk_fit_\d{8}_\d{6}_\d{6}",folder.name),"folder")
    source=lambda:{str(p.relative_to(ROOT)):digest(p) for p in (
        HERE,TB,RTL,HERE.with_name("support_hw.py"),HERE.with_name("test_center_xyz.py"))}
    hashes=source()
    text=""
    expected=[]
    x,y,_=layout()
    q=np.zeros((480,640),"u2")
    c=np.full_like(q,2,dtype="u1")
    for n,v in enumerate(observations()):
        q[y,x]=v
        ref=fit(q,c)
        text+="".join(f"{k:04x}\n" for k in v)
        if ref["accepted"]:
            check(ref["c"]%32==0,"noninteger origin")
            expected.append([n,3521,1,ref["code"],ref["score"],ref["gx"],ref["gy"],ref["c"]//32,ref["inliers"]])
        else:expected.append([n,3521,0,0,0,0,0,0,0])
    samples=folder/"samples.hex"
    if write:
        with samples.open("x",newline="\n") as f:f.write(text)
        launch(folder,TB.stem,{"N":len(expected)},[RTL,TB])
    check(samples.read_text()==text and hashes==source(),"inputs changed")
    got=[]
    for line in (folder/"simulate.log").read_text().splitlines():
        if line.startswith("F "):
            a=list(map(int,line.split()[1:]))
            check(a==expected[len(got)],f"got {a} expected {expected[len(got)]}")
            got.append(a)
    check(len(got)==len(expected) and len(got)==200,"incomplete")
    return dict(physical=False,sources=hashes,tools=[digest(IVER),digest(VVP)],frames=len(got),
                accepted=sum(v[2] for v in got),cycles=got[0][1],
                artifacts={p:digest(folder/p) for p in ("test.vvp","compile.log","simulate.log","samples.hex")})


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    a=p.parse_args()
    if a.check:
        target=a.check.resolve()
        check(target.parent==OUT,"receipt")
        check(read(target)==run(SIM/target.stem,False),"changed receipt")
    else:
        d=SIM/("desk_fit_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        d.mkdir()
        print(d,flush=True)
        target=OUT/(d.name+".json")
        save(target,run(d,True))
    print("PASS",target,digest(target))


if __name__=="__main__":main()

