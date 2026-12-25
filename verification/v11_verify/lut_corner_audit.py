"""Fixed-map, held-out corner transfer. No pose fitting, calibration, thresholds or board traffic."""
from live_binding import ROOT,RESULTS,store,stamp,sha,get,Path,np,cv2,require,stats
from optical_gate import payload,stage
import scene_stage,light_stage
from physical_profile_v10 import pad
from field_optics import undo,project
import argparse


def actual(nodes,uv):
    # Each integer raster centre uses the Q12.4 coordinate rounded by the FPGA
    # after two-dimensional interpolation of the prequantized 16-pixel nodes.
    # Between lattice samples evaluate the continuous bilinear interpolant.
    x=np.clip(uv,[0.,0.],[638.99999,478.99999])
    p=np.floor(x)
    a,b=(x-p).T[:,:,None]
    def raster(offset):
        return np.floor(project(nodes,p+offset)*16.+.5)/16.
    return ((raster([0.,0.])*(1.-a)+raster([1.,0.])*a)*(1.-b)
          + (raster([0.,1.])*(1.-a)+raster([1.,1.])*a)*b)


def invert(grid,eye,xy):
    v,valid=undo(grid,eye,xy)
    require(valid.all(),"held-out point outside grid")
    table=np.frombuffer(grid,dtype="<i2").reshape(31,41,4)[:,:,2*eye:2*eye+2]/16.
    w=v.copy()
    for _ in range(14):w+=xy-actual(table,w)
    require(np.all(w>=0) and np.all(w<[639.,479.]) and np.max(abs(xy-actual(table,w)))<.001,
            "unresolved map inverse")
    return v,w


def summarize(p,q,cam):
    yr=abs(p[:,1]-q[:,1])
    d=p[:,0]-q[:,0]-(cam["P1"][0][2]-cam["P2"][0][2])
    require(d.min()>0 and p.shape==q.shape and len(d)%54==0,"unsupported corner set")
    # The geometry follows left raster + disparity. This is a scale sanity
    # check using subpixel feature pairs. It is not an accuracy test of SGM.
    K=np.asarray(cam["P1"])
    z=K[0,0]*cam["baseline_mm"]/d
    rays=np.column_stack((p,np.ones(len(p))))@np.linalg.inv(K[:,:3]).T
    a=(rays*z[:,None]).reshape(-1,6,9,3)
    width=np.linalg.norm(a[:,:,-1]-a[:,:,0],axis=2)/(8*cam["square_mm"])
    height=np.linalg.norm(a[:,-1]-a[:,0],axis=2)/(5*cam["square_mm"])
    return dict(vertical_px=stats(yr.tolist()),above_one=int((yr>1.).sum()),disparity=stats(d.tolist()),
                apparent_span_abs_pct=stats((100.*abs(np.r_[width.flatten(),height.flatten()]-1.)).tolist()))


def audit(run):
    is93=run.startswith("scene_")
    is94=run.startswith("light_")
    cfg=(light_stage if is94 else scene_stage if is93 else stage).check(run)
    root=stage.PDS/run
    p=get(root/"src/depth_profile.json")
    require(p["proof"]["kind"]=="ipad" and cfg["epoch"]==(94 if is94 else 93 if is93 else 92),"bound tablet profile")
    grid=(light_stage.payload if is94 else scene_stage.payload if is93 else payload)(root,p)
    d,training,held,_=pad.read(p["proof"]["key"])
    a=get(d/"calib_640x480.json")
    require(sha(d/"calib_640x480.json")==p["source_sha256"] and
            all(i not in a["fit_ids"] and i%5==0 for i,_,_ in held),"pose groups overlap")
    raw=[np.concatenate([row[i].reshape(-1,2).astype(float) for row in held]) for i in (1,2)]
    mapped=[]
    for eye,y in enumerate(raw):
        K,D,R,P=[np.asarray(a[k+str(eye+1)]) for k in "KDRP"]
        ideal=cv2.undistortPointsIter(y.reshape(-1,1,2),K,D,R,P,pad.EPS).reshape(-1,2)
        v,w=invert(grid,eye,y)
        mapped.append((ideal,v,w))
    left,right=mapped
    result=dict(run=run,binding=sha(root/("light.json" if is94 else "scene.json" if is93 else "optic.json")),grid=p["payload_sha256"],profile=cfg["profile"],
                train_count=len(training),hold_count=len(held),n=len(raw[0]),
                raw_vertical_px=stats(abs(raw[0][:,1]-raw[1][:,1]).tolist()),
                ideal=summarize(left[0],right[0],a),nodes=summarize(left[1],right[1],a),
                raster=summarize(left[2],right[2],a),entry=sha(Path(__file__)),
                mapper=sha(Path(__file__).with_name("field_optics.py")),images_redetected=False)
    expected=get(d/"heldout.json")
    require(abs(expected["rect_y_px"]["p95"]-result["ideal"]["vertical_px"]["p95"])<.00001,
            "reference projection changed")
    dest=RESULTS/("grid_corners_"+stamp()+".json")
    store(dest,result)
    print(dest.name,"RAW",result["raw_vertical_px"])
    for what in ("ideal","nodes","raster"):print(what,result[what])
    return result


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("run")
    audit(arg.parse_args().run)
