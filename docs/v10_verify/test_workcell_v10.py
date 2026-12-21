"""Negative controls and exact boundary parity for a completed-component gate."""
from test_desk_strip_v10 import BIN,ROOT,Path,TemporaryDirectory,np,os,subprocess
from test_metric_scene_v10 import config,geom,synthetic,throws
from workcell_overlay_v10 import RTL,rebind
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
        area=rng.choice([120,121,122,145,180,210,w*h])
        cutoff=rng.choice([16,121,138,200,220])
        v,p=x+w-1,y+h-1
        accepted=closing and not reset and (159<=x<=v<=481) and (9<=y<=p<=470) and (
                      min(w,h)>=7 and area>=max(121,cutoff))
        head=0
        for field in (x,x,y,v,p):head=(head<<12)+field
        blob=(head<<120)+(area<<100)+rng.getrandbits(100)
        packed=(int(accepted)<<202)+(int(reset)<<201)+(int(closing)<<200)+(cutoff<<180)+blob
        yield "%051x\n"%packed

def check():
    f=geom.workcell_v10
    q=np.zeros((480,640),np.uint16)
    # A large edge-connected fragment must not outrank two equally sized
    # genuine cells, nor can cropping it give it a new label inside the ROI.
    q[45:108,433:530]=810
    q[9:20,159:170]=900
    q[460:471,471:482]=950
    q[220:231,220:231]=1000
    q[220,220]=0
    q[251:281,320:326]=942
    q[8:19,250:270]=955
    y,info=f.admitted(q)
    assert info["admissible"]==2 and info["components"]==6 and (y>0).sum()==242
    assert y[9,159]==900 and y[470,481]==950
    proposal=geom.proposal(y,config()["params"])
    assert proposal['x0']==159 and proposal['y0']==9
    rect=np.array([[159,9],[169,9],[169,19],[159,19]]*2)
    assert f.agrees(rect,proposal) and not f.agrees(rect+20,proposal)
    assert not f.agrees(rect-1,proposal) and not f.agrees(rect,None)
    engine=geom.FrameGeometry(rebind(config()))
    c=np.full_like(q,130,dtype=np.uint8)
    eyes=np.zeros((2,480,640),np.uint8)
    q.fill(900)
    q[60:115,50:160]=2400
    # No object inside the cell. The alert remains active.
    a=synthetic(engine,q,c,eyes,None,geom.sectors(q,c,engine.p))
    assert engine.check(a)["global_alert"]==2
    assert engine.inspect(a)["reason"]=="no_interior_component"
    q[120:135,213:241]=1200
    pred=geom.proposal(np.where(q==1200,q,np.uint16(0)),engine.p)
    b=synthetic(engine,q,c,eyes,pred,geom.sectors(q,c,engine.p))
    assert engine.check(b)["proposal"]==pred
    throws(engine.check,dict(b,cfg_epoch=91))
    print("PASS completed components, 121/120, boundary/skinny, ties and preservation of alarm")
    test=Path(__file__).with_name("tb_workcell_v10.sv")
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    with TemporaryDirectory(dir=ROOT/".sim_out/v10",prefix="cell_") as tmp:
        d=Path(tmp)
        (d/"components.hex").write_text("".join(records()),encoding="ascii")
        subprocess.run([BIN/"iverilog.exe","-g2012","-s","tb_workcell_v10","-o","sim.vvp",RTL,test],
            env=env,cwd=d,check=True,timeout=45)
        subprocess.run([BIN/"vvp.exe","sim.vvp"],env=env,cwd=d,check=True,timeout=45)
if __name__=="__main__":check()
