"""Small moving target, stationary stereo background. No camera or holdout required."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
from station_motion_v9 import np,cv2,screen,spans,observe,project,validate,OUTPUT
from temporal_v7 import static_pair
from itertools import product
import copy

CAM=dict(fx=612.,fy=614.,cx=319.5,cy=239.5,baseline_mm=30.4,d_cx=.2)
XYZ=np.array(list(product((-48.,48.),(-18.,18.),(2965.,3035.))))
QUIET=[0.]*8


def mock(moves,*,contrast=77,noise=1.,xyz=XYZ):
    # Same unchanging background throughout. Each edge is anti-aliased.
    rng=np.random.default_rng(81210)
    background=cv2.GaussianBlur(rng.normal(104.,14.,size=(480,640)).astype("f"),(5,5),1.)
    frames=[{} for _ in range(8)]
    for eye,name in enumerate(("left","right")):
        img=background if not eye else np.roll(background,-6,axis=1)
        poly=project(xyz,CAM,eye)
        x,y,w,h=cv2.boundingRect(poly.astype("f"))
        x-=8;y-=8;w+=16;h+=16
        for i,shift in enumerate(moves[eye]):
            tile=img[y:y+h,x:x+w]
            area=np.zeros((h*8,w*8),"u1")
            v=(poly-[x,y]+[shift,0.]+.5)*8-.5
            cv2.fillConvexPoly(area,cv2.convexHull(np.rint(v).astype("i")),255)
            alpha=cv2.GaussianBlur(cv2.resize(area,(w,h),interpolation=cv2.INTER_AREA).astype("f")/255.,(7,7),.91)
            result=img.copy()
            result[y:y+h,x:x+w]=tile+(104.+contrast-tile)*alpha
            result+=rng.normal(0.,noise,size=result.shape).astype("f")
            result+=int((i+eye)%3)-1
            frames[i][name]=np.clip(np.rint(result),0.,255.).astype("u1")
    return frames


def tried(frames):
    packet={k:None for k in OUTPUT}
    packet.update(n=8,dimensions_mm=[96.,70.,36.],corners_xyz_mm=XYZ.tolist(),first=1,last=8)
    out=screen(packet,frames,CAM)
    assert "reason" not in packet and screen(dict(packet,n=1),[frames[-1]],CAM)["n"]==1
    if "reason" in out:
        assert not OUTPUT.intersection(out) and out["first"]==1 and out["last"]==8
        return out["reason"]
    validate(out["object_motion"],packet["corners_xyz_mm"],CAM)
    return out["object_motion"]


def roundtrip():
    from test_contest_measure import scene,sample_id,POLICY
    from station_motion_v9 import measure
    from contest_audit_v9 import box_evidence
    from contest_record_v9 import dump
    import json
    f,lock=scene()
    fs=[dict(f,frame_id=(0xfffffffc+j)&0xffffffff,seconds=1+j/30,
             certificate=dict(f["certificate"],tick=(900000*(j-3))&0xffffffffffffffff)) for j in range(8)]
    result=json.loads(dump(measure(fs,lock)))
    assert "dimensions_mm" in result and "object_motion" in result,result.get("reason")
    def verify(record):
        box_evidence(record,{sample_id(f):f for f in fs},POLICY,lock.cam,local_motion=True)
    verify(result)
    for fault in ("absent","tampered","global","wrong_id","wrong_eye"):
        r=copy.deepcopy(result)
        witness=r["object_motion"]
        if fault=="absent":del r["object_motion"]
        if fault=="tampered":witness["eyes"][0]["moves"][3][0]=2.
        if fault=="global":r["motion"][0]=1.5
        if fault=="wrong_id":witness["frame_keys"][0][3]+=1
        if fault=="wrong_eye":witness["eyes"].reverse()
        try:verify(r)
        except ValueError:continue
        raise AssertionError("altered burst accepted "+fault)
    print("PASS stationary training image x8, wrapped identity, motion witness checks")


def main():
    cv2.setNumThreads(1)
    quiet=mock([QUIET,QUIET])
    ok=tried(quiet)
    assert isinstance(ok,dict),ok
    a=validate(ok,XYZ,CAM)
    print("stationary",a)
    # Change only the true image centre of a small target. The camera and the
    # far larger background remain fixed. Only the motion gate is tested here.
    moves=[0.,.125,.25,.375,.5,.625,.75,.875]
    zig=[0.,.125,.25,.25,.125,0.,-.125,-.25]
    for k in ((moves,moves),(QUIET,moves),(moves,QUIET),(zig,zig)):
        run=mock(k)
        data=np.array([[f["left"],f["right"]] for f in run])
        _,d=static_pair(data)
        outcome=tried(run)
        print("global",np.round(d,4),"local",outcome if isinstance(outcome,str) else validate(outcome,XYZ,CAM))
        assert outcome=="object_motion"
    assert isinstance(tried(mock([QUIET,QUIET],contrast=37,noise=1.8)),dict)
    for error in ("unequal","nan","lost","changed","bad_radius","silent"):
        b=copy.deepcopy(ok)
        if error=="unequal":b["eyes"][1]["moves"][7][0]=1.
        if error=="nan":b["eyes"][0]["scatter"][1]=float("nan")
        if error=="lost":b["eyes"].pop()
        if error=="changed":b["max_px"]=3.
        if error=="bad_radius":b["eyes"][0]["radius_px"]+=1.
        if error=="silent":b["eyes"][0]["scatter"][4]=.5
        try:validate(b,XYZ,CAM)
        except ValueError:continue
        raise AssertionError("altered witness accepted "+error)
    roundtrip()
    print("PASS binocular small-object motion")

if __name__=="__main__":main()

