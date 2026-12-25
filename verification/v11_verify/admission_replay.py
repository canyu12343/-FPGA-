"""Pre-fit E92 component selection and an existing scene-wide detector on TRAIN VGA.

No live-program certificates are produced. The test is a sensitivity analysis
of a component veto on the original Q6 planes. The x/y box decision uses no
intrinsics. Nonzero d_cx profiles are *not* declared compatible board images.
"""
from dev_pixels import (np,cv2,cam_ok,observations,ROOT,SIM,WORK,sha,Path,store,require,INPUT_SHA,time)
from geometry_v10 import metric_scene_v10 as m,fast_location

def ccl(q,c,cam):
    a,n=m.desk_strip_v10.foreground(q,c)
    plane,t=m.workcell_v10.admitted(np.where(a,q,np.uint16(0)))
    p=dict(FB_MM_Q4=round(cam["fx"]*cam["baseline_mm"]*64),
           FX_INT=round(cam["fx"]),FY_INT=round(cam["fy"]),CX_INT=round(cam["cx"]),CY_INT=round(cam["cy"]))
    hit=m.proposal(plane,p)
    bbox=[hit[k] for k in ("x0","y0","x1","y1")] if hit else None
    return dict(rows=n,box=bbox,**t)

def replay():
    rows=[]
    code=[Path(__file__),Path(m.__file__),Path(m.desk_strip_v10.__file__),Path(m.workcell_v10.__file__),Path(fast_location.__file__)]
    seal=lambda:{p.name:sha(p) for p in code}
    original=seal()
    for i,key,cam,a in observations("vga"):
        cam_ok(a,cam)
        l,r,q,c=a
        vote=ccl(q,c,cam)
        _,p,ms=fast_location.preview(l,r,q,c,cam)
        pos=p.get("position") if p["found"] else None
        obs=dict(box=[int(z) for z in pos["box"]],xyz=list(map(float,pos["xyz_mm"]))) if pos else None
        rows.append(dict(i=i,key=key,strict=vote,scene=obs,ms=ms))
        if i%100==0:print(i,flush=True)
    require(len(rows)==572 and seal()==original,"incomplete replay")
    print("DONE",store(WORK/"admission.json",dict(source=original,inputs=INPUT_SHA,rows=rows,train_only=True,physical=False)))
if __name__=="__main__":replay()
