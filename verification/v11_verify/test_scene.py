"""No camera. Independent fixed-point parity and negative pattern tests."""
from dev_pixels import WORK
from physical_profile_v10 import np,ROOT,fixed,Path
from geometry_v11.scene import foreground
from tempfile import TemporaryDirectory
import os,subprocess
HERE=Path(__file__).resolve().parent
RTL=ROOT/"hardware/fpga_core/v11_live/scene_gate_v11.v"
TEST=HERE/"tb_scene_gate_v11.sv"
BIN=Path("D:/cerc01/oss-cad-suite/bin")
def example():
    rng=np.random.default_rng(73821)
    y,x=np.mgrid[:480,:640]
    # Include sloping tables with both signs, large unknown regions and
    # exact impulse, span, invalid and confidence thresholds.
    q=300+7*y+np.where(y>240,-1,1)*((x-320)//5)+rng.integers(-5,6,x.shape)
    conf=np.full(x.shape,130,np.uint8)
    q[60:408,237:419]+=192
    conf[rng.random(x.shape)<.14]=146
    q[rng.random(x.shape)<.04]=65535
    q[282:300,96:160]=0
    q[302:320,481:544]=65535
    q[323:341,482:543]+=700
    q[343:350,482:543]=rng.integers(1000,1500,(7,61))
    q[354:360]=400;conf[354:360]=2
    q[354,278:282]=404;q[355,260:262]=403;q[356,203]=720
    q[357,10:15]=6080;q[358,480:495]=6081;q[359,55:61]=416
    q[420]=8191;conf[421]=0
    q[441:461]=940;conf[441:461]=2
    q[442,220:275]=944;q[443,256:259]=943
    q[462:466]=820;conf[462:466]=130
    q[462:466,98:159]=65535
    q[462,200:207]=[63,64,6080,6081,222,222,222]
    conf[462,204:207]=[2,128,146]
    q[463,40:42]=[2048,2113]
    q[466]=940;conf[466]=130
    q[466,310:312]=944
    q[466,300]=1100
    q=q.astype(np.uint16)
    fg,n=foreground(q,conf)
    assert fg[354,278:282].all() and not fg[355,260:262].any()
    assert not fg[356,203] and not fg[357].any() and not fg[358].any()
    assert fg[442,220:275].all() and not fg[443].any()
    assert fg[282:300].any() and fg[302:320].any() and fg[323:341].any()
    assert fg[462,200:207].tolist()==[False,True,True,False,False,False,False]
    assert fg[463,40] and not fg[463,41]
    assert fg[466,310:312].all() and not fg[466,300]
    return q,conf,fg,n
def main():
    WORK.mkdir(parents=True,exist_ok=True)
    q,c,g,n=example()
    data=q.astype(np.uint32)+(c.astype(np.uint32)<<16)+(g.astype(np.uint32)<<24)
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    with TemporaryDirectory(dir=WORK,prefix="scene_") as tmp:
        d=Path(tmp)
        np.savetxt(d/"stim.hex",data,fmt="%07x")
        subprocess.run([BIN/"iverilog.exe","-g2012","-s","tb_scene_gate_v11","-o","test.vvp",RTL,TEST],
                   env=env,cwd=d,check=True,timeout=45)
        subprocess.run([BIN/"vvp.exe","test.vvp",f"+ROWS={n}",f"+COUNT={int(g.sum())}"],
                   env=env,cwd=d,check=True,timeout=180)
    print("PASS independent mask",fixed(RTL))
if __name__=="__main__":main()
