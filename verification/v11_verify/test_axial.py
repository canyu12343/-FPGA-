"""Bit-exact signed Q6 support test. --replay requires sealed VGA development trials."""
from dense_predict import (SETS,record,source,path,sha,Path,WORK,get,store,require,np,
                           argparse,model,wire,hashlib)
import subprocess
import os
import tempfile

HERE=Path(__file__).resolve().parent
RTL=HERE.parents[1]/"hardware/pds_board_vga64/contest_v11/axial_support_v11.v"
DRIVER=HERE/"axial_driver.cpp"


def compile_model(d):
    suite=Path(os.environ.get("OSS_CAD_SUITE","D:/cerc01/oss-cad-suite"))
    cc=Path(os.environ.get("MINGW_BIN","D:/computer/mingw64/bin"))
    v=suite/"share/verilator"
    env=dict(os.environ,VERILATOR_ROOT=str(v),PATH=os.pathsep.join(
        [str(cc),str(suite/"bin"),os.environ["PATH"]]))
    with (d/"build.log").open("xb") as fp:
        def run(args):
            p=subprocess.run(args,env=env,stdout=fp,stderr=subprocess.STDOUT,cwd=d,timeout=180)
            if p.returncode:
                fp.flush()
                print((d/"build.log").read_text(errors="replace")[-1600:])
                p.check_returncode()
        run([suite/"bin/verilator_bin.exe","--cc","--top-module","axial_support_v11",
             "-Wno-WIDTH","--Mdir",d,RTL])
        inc=v/"include"
        exe=d/"check.exe"
        run([cc/"g++.exe","-std=c++17","-O2","-Wno-attributes","-I",d,"-I",inc,
             "-I",inc/"vltstd",DRIVER,inc/"verilated.cpp",inc/"verilated_threads.cpp",
             *sorted(d.glob("*.cpp")),"-lpsapi","-static","-o",exe])
    return exe


def fixtures():
    rng=np.random.default_rng(139)
    a=np.frombuffer(rng.bytes(640*480*7),wire.DTYPE).reshape(480,640).copy()
    x,y=np.meshgrid(np.arange(640),np.arange(480))
    for k in range(8):
        q,c=a["disp_q"],a["conf"]
        q[:]=np.uint16(1885)
        c[:]=67
        if k==1:q[:]=(2500+2*x-y)
        if k==2:q[:]=65535;c[:]=0
        if k==3:
            q[:]=rng.integers(0,6144,q.shape)
            c[:]=rng.integers(0,256,q.shape)|1
            c[:]|=(c&128)>>1  # A peak entails a supported centre.
        if k==4:
            codes=np.array([0,1,31,32,33,127,128,129,6142,6143,65535])
            q[:]=codes[(x//16+y//2)%len(codes)]
            c[q==65535]=0
        if k==5:
            q[:]=np.minimum(6143,x*16+y*2)
            c[(x+y)%9==0]=83
            c[x%6==1]=3
        if k==6:
            noise=np.array([-129,-128,-33,-32,-16,-15,0,0,0,0,16,17,32,33,128,129])
            q[:]=rng.choice(noise,q.shape)+2400
        if k==7:
            q[:]=np.clip(10*x-4*y,0,6143)
            c[:]=195
        mask,_=record(a)
        if k==0:require((mask&16!=0).sum()==632*472,"boundary")
        if k==2:require(not np.any(mask&16),"invalid acceptance")
        yield a,mask


def replay():
    for name,(n,m) in SETS.items():
        sealed=get(path(name)/"dense_A.json")
        for i,row in enumerate(sealed["groups"]):
            d=path(name)/("group_%02d"%i)
            require(sha(d/"summary.json")==row["source"],"development sources")
            v=get(d/"summary.json")
            require(v["inputs"]["generated_in_memory"] and not v["inputs"]["physically_captured"] and
                    len(v["frames"])==m,"source class")
            for r,b in zip(v["frames"],row["rows"],strict=True):
                a=source(d,r)
                bits,h=record(a)
                require(b==dict(frame=r["seq"],pixel=r["hash"],**h),"support prediction differs")
                yield a,bits
        require(len(sealed["groups"])==n,"group count")
        print("REPLAY",name,n*m,flush=True)


def trial(exe,items):
    count=pixels=0
    digest=hashlib.sha256()
    with subprocess.Popen([exe],stdin=subprocess.PIPE,stdout=subprocess.PIPE) as p:
        try:
            for frame,bits in items:
                payload=np.empty((480,640,8),"u1")
                payload[:,:,:7]=frame.view("u1").reshape(480,640,7)
                payload[:,:,7]=bits>>4&1
                digest.update(memoryview(payload))
                p.stdin.write(memoryview(payload))
                count+=1
                pixels+=int(payload[:,:,7].sum())
            p.stdin.close()
            p.wait(timeout=60)
            report=p.stdout.read().decode().split()
        except BaseException:
            if p.poll() is None:p.kill()
            raise
        require(p.returncode==0 and report[:3]==["PASS",str(count),str(count*640*480)],"mismatch")
    return dict(frames=count,words=count*640*480,support=pixels,clocks=int(report[-1]),
                digest=digest.hexdigest())


def run(label):
    WORK.mkdir(exist_ok=True,parents=True)
    if label:
        require(label.isalnum(),"tag")
        receipt=WORK/("axial_replay_"+label+".json")
        require(not receipt.exists(),"new receipt required")
    current=lambda:{p.name:sha(p) for p in (RTL,DRIVER,Path(__file__),Path(model.__file__),
                                          HERE/"dense_predict.py",Path(wire.__file__))}
    code=current()
    with tempfile.TemporaryDirectory(dir=WORK) as tmp:
        program=compile_model(Path(tmp))
        fx=trial(program,fixtures())
        print("FIXTURES",fx,flush=True)
        if label:
            series=trial(program,replay())
            require(code==current(),"sources changed")
            print("PASS",series,store(receipt,dict(code=code,sim=sha(program),fixtures=fx,
                replay=series,physical=False),True),flush=True)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--replay")
    run(ap.parse_args().replay)
