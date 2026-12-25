"""Negative controls and exact boundary parity for a completed-component gate."""
from test_scene import BIN,ROOT,Path,TemporaryDirectory,np,os,subprocess
from dev_pixels import WORK
from geometry_v11 import scene as f
RTL=ROOT/"hardware/fpga_core/v11_live/rank_v11.v"
import random

def records():
    rng=random.Random(2703)
    for i in range(8192):
        reset=not (i%167)
        closing=rng.randrange(5)!=0
        x=rng.choice([155,158,159,160,250,408,412,461,462])
        y=rng.choice([7,8,9,10,60,380,422,451,452])
        w=rng.choice([6,7,11,15,20,21,41])
        h=rng.choice([6,7,11,20,21,37])
        area=rng.choice([120,121,240,483,484,485,490,520,710,w*h])
        cutoff=rng.choice([16,121,483,484,520])
        v,p=x+w-1,y+h-1
        accepted=closing and not reset and (159<=x<=v<=481) and (9<=y<=p<=470) and (
                      min(w,h)>=7 and area>=max(484,cutoff))
        head=0
        for field in (x,x,y,v,p):head=(head<<12)+field
        blob=(head<<120)+(area<<100)+rng.getrandbits(100)
        packed=(int(accepted)<<202)+(int(reset)<<201)+(int(closing)<<200)+(cutoff<<180)+blob
        yield "%051x\n"%packed

def check():
    WORK.mkdir(parents=True,exist_ok=True)
    q=np.zeros((480,640),np.uint16)
    # A large edge-connected fragment must not outrank two equally sized
    # genuine cells, nor can cropping it give it a new label inside the ROI.
    q[45:108,433:530]=810
    q[9:31,159:181]=900
    q[449:471,460:482]=950
    q[220:242,220:242]=1000
    q[220,220]=0
    q[251:341,320:326]=942
    q[8:38,250:270]=955
    y,info=f.admitted(q)
    assert info["admissible"]==2 and info["components"]==6 and (y>0).sum()==968
    assert y[9,159]==900 and y[470,481]==950
    assert not y[220:242].any() and not y[45:108].any()
    print("PASS completed components, 484/483, boundary and skinny")
    test=Path(__file__).with_name("tb_rank_v11.sv")
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    with TemporaryDirectory(dir=WORK,prefix="rank_") as tmp:
        d=Path(tmp)
        (d/"components.hex").write_text("".join(records()),encoding="ascii")
        subprocess.run([BIN/"iverilog.exe","-g2012","-s","tb_rank_v11","-o","sim.vvp",RTL,test],
            env=env,cwd=d,check=True,timeout=45)
        subprocess.run([BIN/"vvp.exe","sim.vvp"],env=env,cwd=d,check=True,timeout=45)
if __name__=="__main__":check()
