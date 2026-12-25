"""Exact centroid arithmetic. No fitted objects, image thresholds or blind data."""
from pathlib import Path
from datetime import datetime
from fractions import Fraction as F
import argparse,hashlib,json,os,random,re,subprocess,statistics
HERE=Path(__file__).resolve()
ROOT=HERE.parents[2]
SIM=ROOT/".sim_out/v9"
OUT=ROOT/"verification/board_test_kit/results_v9"
RTL=ROOT/"hardware/fpga_core/center_xyz_v9.v"
TB=HERE.with_name("tb_center_xyz_v9.sv")
BIN=Path("D:/cerc01/oss-cad-suite/bin")
IVER=BIN/"iverilog.exe"
VVP=BIN/"vvp.exe"
CASES={
  "vga":("586","586","320","240","30.4",6),
  "subpixel":("613.6789","612.2015","319.487","241.84","30.397",6),
  "tie":("512","512","320","240","32",6),
  "high":("1172","1168.32","643.173","354.936","30.397",6),
  "legacy":("586","586","320","240","30",4)}


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def check(ok,why):
    if not ok:raise ValueError(why)
def read(f):return json.loads(f.read_bytes())
def save(f,d):
    with f.open("x",encoding="utf8") as out:json.dump(d,out,indent=2,allow_nan=False)
def signed_round(x):return (1 if x>=0 else -1)*int(abs(x)+F(1,2))


def params(camera):
    fx,fy,cx,cy,B,bits=map(F,camera)
    check(bits in (4,6) and min(fx,fy,B)>0 and min(cx,cy)>=0,"camera")
    g=B*(1<<int(bits))
    a=dict(CX=signed_round(cx*256),CY=signed_round(cy*256),GX=signed_round(g*4096),
           GY=signed_round(g*fx*4096/fy),GZ=signed_round(g*fx*256))
    for k,b in zip(a,(20,20,24,24,32)):
        check(int(k.startswith("G"))<=a[k]<1<<b,"coefficient width "+k)
    return a


def project(x,p):
    a,u,v,d=x
    if not a or d<a:return (1,0,0,0)
    truth=(F((u*256-a*p["CX"])*p["GX"],d*2**20),F((v*256-a*p["CY"])*p["GY"],d*2**20),
           F(a*p["GZ"],d*256))
    point=list(map(signed_round,truth))
    if max(map(abs,point))>2**31-1 or point[2]<=0:return (1,0,0,0)
    return 0,*point


def analytic(x,camera):
    n,u,v,d=x
    fx,fy,cx,cy,B,bits=map(F,camera)
    scale=B*(1<<int(bits))/d
    return [float((u-n*cx)*scale),float((v-n*cy)*scale*fx/fy),float(n*scale*fx)]


def legacy(x,camera):
    n,u,v,d=x
    fx,fy,cx,cy,B,bits=map(F,camera)
    z=signed_round(fx*B*(1<<int(bits)))*n//d
    def axis(uv,c,f):
        dx=uv//n-signed_round(c)
        return (1 if dx>=0 else -1)*(abs(dx)*(z&0xfffff)//signed_round(f))
    return axis(u,cx,fx),axis(v,cy,fy),z


def fixed_cases(tag):
    yield (2,641,481,4096)
    yield (2,639,479,4096)
    yield (1,1,1,1)
    yield (100,32099,24099,38000)
    yield (921600,921600*1279,921600*719,921600*6143)
    yield (2**20-1,2**32-1,2**32-1,2**34-1)
    yield (2**20-1,0,0,2**20-1)
    yield (0,0,0,0)
    yield (1,2,3,0)
    yield (2,0,0,1)
    yield (1,0,0,2**34-1)
    yield (1,2**32-1,0,1)
    yield (1,0,2**32-1,1)
    yield (2**20-1,0,0,2**33+123)


def design(tag):
    yield from fixed_cases(tag)
    rng=random.Random(178612)
    w,h=(1280,720) if tag=="high" else (640,480)
    camera=CASES[tag]
    maxq=96*(1<<camera[-1])-1
    for _ in range(128):
        n=rng.randint(1,w*h)
        yield n,rng.randrange(n*(w-1)),rng.randrange(n*(h-1)),rng.randint(n,n*maxq)
    for z in (500,1000,2000,3000):
        fx,_,_,_,b,s=map(F,camera)
        d=fx*b*(1<<int(s))/z
        for _ in range(100):
            n=rng.randint(90,18000)
            yield (n,rng.randrange(n*w//8,7*n*w//8),rng.randrange(n*h//8,7*n*h//8),
                   signed_round(n*d)+rng.randint(-n//3,n//3))


def packet(values):
    n=0
    for i,(v,w) in enumerate(zip(values,(20,32,32,34,1,32,32,32),strict=True)):
        check(0<=v<1<<w if i<5 else -(1<<31)<=v<1<<31,"value outside test domain")
        n=n*(1<<w)+(v%(1<<w))
    return f"{n:054x}\n"


def launch(folder,top,param,src):
    env=dict(os.environ,PATH=os.pathsep.join([str(BIN),str(BIN.parent/"lib"),os.environ["PATH"]]))
    flags=[f"-P{top}.{k}={v}" for k,v in param.items()]
    for log,cmd in [("compile",[IVER,"-g2012","-s",top,*flags,"-o","test.vvp",*src]),("simulate",[VVP,"test.vvp"])]:
        with (folder/(log+".log")).open("xb") as f:
            p=subprocess.run(list(map(str,cmd)),cwd=folder,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=1200)
        check(p.returncode==0,(folder/(log+".log")).read_text(errors="replace")[-720:])


def run(folder,write):
    check(folder.resolve().parent==SIM and re.fullmatch(r"center_xyz_\d{8}_\d{6}_\d{6}",folder.name),"run folder")
    hash_inputs=lambda:{"sources":{p.relative_to(ROOT).as_posix():digest(p) for p in [RTL,TB,HERE]},
                        "tools":{p.name:digest(p) for p in [IVER,VVP]}}
    start=hash_inputs()
    rows={}
    for tag,camera in CASES.items():
        p=params(camera)
        x=list(design(tag))
        pairs=[(v,project(v,p)) for v in x]
        data="".join(packet((*item,*result)) for item,result in pairs).encode("ascii")
        d=folder/tag
        path=d/"vectors.hex"
        if write:
            d.mkdir()
            with path.open("xb") as f:f.write(data)
            launch(d,"tb_center_xyz_v9",dict(p,N=len(x)),[RTL,TB])
        logs=(d/"simulate.log").read_text()
        expect=f"PASS XYZ records={len(x)} errors={sum(a[0] for _,a in pairs)} max=209 resets=17"
        check(path.read_bytes()==data and logs.splitlines()[0]==expect and not (d/"compile.log").read_bytes()
              and logs.count("$finish called")==1 and not re.search("WARNING|ERROR|FATAL",logs),"bad test "+tag)
        if tag=="tie":
            check(pairs[0][1]==(0,1,1,512) and pairs[1][1]==(0,-1,-1,512),"half ties")
        arms={}
        for i,z in enumerate((500,1000,2000,3000)):
            original=[]
            proposed=[]
            for item,value in pairs[len(x)-400+100*i:len(x)-300+100*i]:
                ref=analytic(item,camera)
                check(value[0]==0,"error in active range")
                err=lambda u:max(abs(a-b) for a,b in zip(u,ref))
                original.append(err(legacy(item,camera)))
                proposed.append(err(value[1:]))
            def info(v):
                return dict(n=len(v),median_mm=statistics.median(v),max_mm=max(v),p95_nearest_mm=sorted(v)[94])
            check(len(proposed)==100 and max(proposed)<.55,"rounding control")
            arms[str(z)]=dict(legacy=info(original),proposed=info(proposed))
        fixed=x[3]
        rows[tag]=dict(parameters=p,camera=list(camera),status=expect,strata=arms,
                       study=dict(raw=list(fixed),physical=analytic(fixed,camera),old=list(legacy(fixed,camera)),
                                  new=list(project(fixed,p)[1:])),artifacts={f.name:digest(f) for f in d.iterdir()})
        print(tag,expect,flush=True)
    check(start==hash_inputs(),"source drift")
    return dict(**start,folder=folder.name,field=False,simulation=True,scope="projection_only",cases=rows)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    a=p.parse_args()
    if a.check:
        target=a.check.resolve()
        check(target.parent==OUT,"receipt")
        check(read(target)==run(SIM/target.stem,False),"changed receipt")
    else:
        d=SIM/("center_xyz_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        d.mkdir()
        print(d,flush=True)
        target=OUT/(d.name+".json")
        save(target,run(d,True))
    print("PASS",target,digest(target))


if __name__=="__main__":main()

