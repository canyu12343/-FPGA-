"""Independent photometric oracle plus RTL handshake test for the staged meter."""
from dev_pixels import (WORK,RESULTS,ROOT,Path,np,cv2,sha,get,store,require,stamp)
from test_scene import BIN,TemporaryDirectory,os,subprocess
import argparse

TB=Path(__file__).with_name("tb_highlight_v11.sv")


def clipped(im):
    # Open each line by 22 columns, then detect two adjacent rows.
    hits=cv2.erode((im>=248).astype("u1"),np.ones((1,22),"u1"),
                   anchor=(0,0),borderType=cv2.BORDER_CONSTANT,borderValue=0)
    present=hits.any(1)
    return np.flatnonzero(present[:-1]&present[1:])


def flags(a,b):
    u,v=map(clipped,(a,b))
    flat=bool(u.size and v.size and np.any(np.abs(u[:,None]-v)<=5))
    lo=min(float(a.mean()),float(b.mean()))
    hi=max(float(a.mean()),float(b.mean()))
    clip=max(int((im>=248).sum()) for im in (a,b))
    direct=clip>=a.size//8 or hi>=164.
    return flat,bool(direct or (flat and lo>=90.)),bool(hi<60 and clip<a.size//32)


def samples():
    rng=np.random.default_rng(41127)
    for i in range(64):
        y=np.full((2,48,64),120,"u1")
        if i==1:
            y[0,16:18,4:26]=248
            y[1,21:23,38:60]=255
        elif i==2:y[:]=180
        elif i==3:y[:]=40
        elif i>=4:
            if i>15:
                y=rng.integers(40,162,size=y.shape,dtype="u1")
                y[rng.random(y.shape)<.05]=255
            y[0,12:14,7:31]=255
            y[1,12+(i%9):14+(i%9),17:40]=250
            if i==4:y[1]=130
            if i==5:y[1,:,38:]=120
            if i==6:y[1,:,16:]=247
            if i==7:y[0,13]=125
            if i==8:y[0,13:15,7:33]=240
            if i==9:y[y==120]=80
            if i==10:y[:,:,0:4]=255
            if i==11:y[0,12:14,7:10]=140
            if i==12:y[1,:4,:]=255
            if i==13:y[1,16:,:]=100
            if i==14:y[0,4:12,4:60]=248
            if i==15:y[0,4:43,4:60]=89
        yield y


def verify(run):
    from light_stage import check,run_dir
    check(run)
    d=run_dir(run)
    src=d/"src"
    p=src/"contest_path_v9.v"
    rtl=src/"highlight_v11.v"
    b=p.read_bytes().split(b"module exposure_meter_v10")
    require(len(b)==2,"meter source")
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    out=RESULTS/("lampcheck_"+stamp()+".json")
    cases=list(samples())
    eyes=np.stack(cases).transpose(0,2,3,1).copy()
    expected=[]
    for arr in cases:
        l,r=arr[:,4:44,4:60]
        bits=flags(l,r)
        n=(int(bits[0])<<2)|(int(bits[1])<<1)|int(bits[2])
        expected.append((n<<32)|((int(l.sum())>>10)<<16)|(int(r.sum())>>10))
    require(expected[1]>>32==6,"local contrast")
    with TemporaryDirectory(dir=WORK,prefix="lamp_") as t:
        wd=Path(t)
        (wd/"meter.v").write_bytes(b"module exposure_meter_v10"+b[-1])
        (wd/"eye.hex").write_text(eyes.tobytes().hex("\n",2)+"\n","ascii")
        (wd/"truth.hex").write_text("".join("%010x\n"%v for v in expected),"ascii")
        subprocess.run([BIN/"iverilog.exe","-g2012","-s","tb_highlight_v11","-o","test.vvp",
                         rtl,"meter.v",TB],env=env,cwd=wd,timeout=30,check=True)
        r=subprocess.run([BIN/"vvp.exe","test.vvp"],env=env,cwd=wd,timeout=120,check=False,
                         capture_output=True,text=True)
        print(r.stdout.strip(),r.stderr.strip())
        r.check_returncode()
        require(r.stdout.startswith("PASS 79 frames"),"meter")
        info={q.name:sha(q) for q in (p,rtl,Path(__file__),TB,wd/"eye.hex",wd/"truth.hex")}
    print(out.name,store(out,dict(implementation=info,generated_only=True,run=run,passed=True,distinct=len(cases)),True))


if __name__=="__main__":
    a=argparse.ArgumentParser()
    a.add_argument("run")
    verify(a.parse_args().run)
