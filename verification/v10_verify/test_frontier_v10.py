"""Flood-fill oracle versus every retired connected component and exact top four.

Exhaust all 4096 small masks, then random odd widths, sparse/dense solids,
broken rows, collisions, ties and maximum-depth sums. No dataset or camera.
"""
import sys,os,random,hashlib,json,subprocess,tempfile
from pathlib import Path
from datetime import datetime
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
RTL=ROOT/"hardware/fpga_core/frontier_ccl_v10.v"
TB=HERE/"tb_frontier_v10.sv"
OUT=ROOT/"board_test_kit/results_v10"
TMP=ROOT/".sim_out/v10"
OSS=Path("D:/cerc01/oss-cad-suite/bin")
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def stamp():return datetime.now().strftime("%Y%m%d_%H%M%S_%f")
def need(ok,s):
    if not ok:raise ValueError(s)
def store(p,r):
    with p.open("x",encoding="utf8") as f:json.dump(r,f,sort_keys=True,indent=2)

def oracle(w,h,fg,q):
    pending=list(fg)
    groups=[]
    for i in range(w*h):
        if not pending[i]:continue
        pending[i]=0
        stack=[i]
        a,b=c,d=i%w,i//w
        n=sx=sy=sd=0
        while stack:
            k=stack.pop()
            x=k%w
            y=k//w
            n+=1;sx+=x;sy+=y;sd+=q[k]
            a=min(a,x);b=min(b,y);c=max(c,x);d=max(d,y)
            if x and pending[k-1]:pending[k-1]=0;stack.append(k-1)
            if x+1<w and pending[k+1]:pending[k+1]=0;stack.append(k+1)
            if y and pending[k-w]:pending[k-w]=0;stack.append(k-w)
            if y+1<h and pending[k+w]:pending[k+w]=0;stack.append(k+w)
        groups.append((i%w,a,b,c,d,n,sx,sy,sd))
    return groups

def pack(t):
    x=0
    for n,v in zip((12,12,12,12,12,20,32,32,36),t):
        need(0<=v<1<<n,"width")
        x=(x<<n)|v
    return x
def unpack(x):
    out=[]
    for n in (36,32,32,20,12,12,12,12,12):
        out.append(x&((1<<n)-1))
        x>>=n
    return tuple(reversed(out))
def winners(groups,cut):
    return [g for g in sorted(groups,key=lambda g:(-g[5],g[2],g[0])) if g[5]>=cut][:4]
def cases(w,h,n):
    rng=random.Random((w<<16)+h)
    for i in range(n):
        if w*h==12:m=[(i>>j)&1 for j in range(12)]
        else:
            if i==0:m=[1]*(w*h)
            elif i==1:m=[0]*(w*h)
            elif i==2:m=[(j+j//w)%2 if w%2==0 else j%2 for j in range(w*h)]
            elif i==3:m=[int(j%w%2==0 or j//w%3==1) for j in range(w*h)]
            elif i==4:m=[int(j%w in (0,w-1) or j//w%2==0) for j in range(w*h)]
            elif i==5:m=[int(j//w%2==0) for j in range(w*h)]
            else:
                d=rng.randrange(1000)
                m=[int(rng.randrange(1000)<d) for _ in range(w*h)]
        cut=[0,1,2,3,4,8,16,65535][i%8]
        mal=0 if w*h==12 or i<8 else (1 if i%59==0 else 2 if i%71==0 else 0)
        q=[rng.randrange(1,65535) if i else 65534 for j in m]
        gaps=[rng.randrange(0,4) if i%3==2 else 0 for j in m]
        yield m,q,cut,mal,gaps

def run(w,h,n):
    expect=[]
    text=[str(n)]
    for fg,q,cut,mal,gap in cases(w,h,n):
        t=oracle(w,h,fg,q)
        expect.append((fg,cut,t,mal))
        text.append("%d %d"%(cut,mal))
        text.append(" ".join("%x"%(g<<17|a<<16|b)for g,a,b in zip(gap,fg,q)))
    arg="\n".join(text).encode()+b"\n"
    env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
    with tempfile.TemporaryDirectory(dir=TMP) as d:
        subprocess.run([OSS/"iverilog.exe","-g2012","-s","tb_frontier_v10","-Ptb_frontier_v10.W="+str(w),
                        "-Ptb_frontier_v10.H="+str(h),"-o","f.vvp",TB,RTL],cwd=d,env=env,check=True)
        p=subprocess.run([OSS/"vvp.exe","f.vvp"],input=arg,capture_output=True,env=env,cwd=d,timeout=320)
    if p.returncode:
        print(p.stderr[-270:],p.stdout[-400:])
        raise RuntimeError("simulation failure")
    found=[]
    frame=0
    total=0
    for line in p.stdout.decode().splitlines():
        data=line.split()
        if not data:continue
        if data[0]=="B":found.append(unpack(int(data[1],16)))
        elif data[0]=="D":
            j,s,k,error=map(int,data[1:5])
            fg,cut,groups,mal=expect[frame]
            top=sum(pack(t)<<(180*a) for a,t in enumerate(winners(groups,cut)))
            if not (j==frame and s==sum(fg) and k==len(groups)==len(found) and
                    sorted(groups)==sorted(found) and error==int(bool(mal)) and int(data[5],16)==top):
                print("mismatch",w,h,j,s,k,error,"expected",sum(fg),len(groups),mal,"top",hex(top),data[5])
                print("missing",sorted(set(groups)-set(found))[:6],"unexpected",sorted(set(found)-set(groups))[:6])
                print("mask",["".join(map(str,fg[j:j+w])) for j in range(0,len(fg),w)][:12])
                raise ValueError("oracle")
            total+=k;frame+=1;found=[]
    need(b"DRAINED" in p.stdout and not found and frame==n,"drain")
    print("PASS",w,h,frame,total,flush=True)
    return dict(width=w,height=h,frames=frame,components=total,input=hashlib.sha256(arg).hexdigest(),
                answers=hashlib.sha256(p.stdout).hexdigest(),invalid=sum(int(t[3]!=0) for t in expect))

if __name__=="__main__":
    result=dict(controller=sha(Path(__file__)),rtl=sha(RTL),bench=sha(TB),
                tests=[run(*t) for t in ((4,3,4096),(3,4,4096),(7,9,320),(16,11,240),(17,13,240))])
    p=OUT/("frontier_small_"+stamp()+".json")
    store(p,result)
    print(p.name,sha(p))
