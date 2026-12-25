"""Training-only sensitivity of one frozen stereo grid.

This measures changes in reconstruction caused by omitting one accepted
calibration view at a time. These synthetic probe rays have NO independent
distance ground truth. There is no refit on holdouts and no profile update.
"""
from physical_profile_v10 import (Path,OUT,BASE,need,pad,verify,sys,cp,np,cv2,
    fixed,load,re)
from datetime import datetime
def quant(x):
    a=np.asarray(x,dtype=float)
    need(np.isfinite(a).all() and a.size>0,"empty statistic")
    return dict(zip(("p50","p95","p99","peak"),np.percentile(abs(a),[50,95,99,100]).tolist()))
def raw_pair(v):
    def optical(j):
        return (np.array(v[k+j]) for k in "KDRP")
    # Uniform samples within the interior of the measuring cell. Avoid
    # boundary distortion and the exterior of the stereo overlap.
    y,x=np.mgrid[48:449:16,184:457:16]
    points=np.c_[x.ravel(),y.ravel()]
    z=np.repeat([500.,1000.,2000.,3000.],len(points))
    points=np.tile(points,(4,1))
    P=np.array(v['P1'])
    xyz=np.column_stack(((points-P[:2,2])/P[0,0],np.ones(len(z))))*z[:,None]
    raw=[]
    for j in ('1','2'):
        k,d,r,p=optical(j)
        origin=np.array([v["baseline_mm"] if j=='2' else 0,0.,0.])
        cam=(xyz-origin)@r
        uv,_=cv2.projectPoints(cam,np.zeros(3),np.zeros(3),k,d)
        need((uv>=0).all() and (uv<[640,480]).all(),"outside the common image")
        raw.append(uv.reshape(-1,1,2))
    return z,points,xyz@np.array(v["R1"]),raw

def sensitivity(v,rays):
    z,uv,x0,raw=rays
    def warp(j):
        K,D,R,P=(np.array(v[k+j]) for k in "KDRP")
        return cv2.undistortPointsIter(raw[int(j)-1],K,D,R,P,pad.EPS).reshape(-1,2)
    left,right=warp("1"),warp("2")
    disparity=left[:,0]-right[:,0]
    expected=(x0@np.array(v["R1"]).T)[:,2]
    need(np.min(disparity)>0,"invalid stereo fit")
    depth=v["fx"]*v["baseline_mm"]/disparity
    return np.c_[left[:,1]-right[:,1],disparity-v["fx"]*v["baseline_mm"]/expected,
                 100*(depth/expected-1.)]

def main(key):
    need(re.fullmatch("[a-f0-9]{64}",key),"profile")
    grid,m=verify(BASE/key)
    need(m["proof"]["kind"]=="ipad","iPad calibration required")
    d,poses,_,receipts=pad.read(m["proof"]["key"])
    ref=load(d/"fit.json")
    poses=[p for p in poses if p[0] in ref["fit_ids"]]
    need([i for i,_,_ in poses]==ref["fit_ids"] and not any(i%5==0 for i,_,_ in poses),"split")
    rays=raw_pair(ref)
    need(np.max(abs(sensitivity(ref,rays)))<.001,"coordinate round trip")
    hist=[]
    for side in (1,2):
        corners=np.vstack([p[side][:,0,:] for p in poses])
        cells=np.histogram2d(corners[:,1],corners[:,0],bins=(3,3),range=((0,480),(0,640)))[0]
        hist.append(dict(ymax=float(corners[:,1].max()),points_per_cell=cells.astype(int).tolist()))
    print("TRAINING ONLY",len(poses),hist,flush=True)
    estimates=[];trials=[]
    for i,_,_ in poses:
        fit=pad.fit([p for p in poses if p[0]!=i],ref["square_mm"])
        trials.append(sensitivity(fit,rays))
        estimates.append(dict(omitted=i,rms=fit["rms"],fx=fit["fx"],baseline_mm=fit["baseline_mm"]))
    z,uv,_,_=rays
    measurements=np.stack(trials)
    outcomes={}
    for distance in (500,1000,2000,3000):
        for name,mask in [("upper",uv[:,1]<160),("middle",(uv[:,1]>=160)&(uv[:,1]<320)),("bottom",uv[:,1]>=320)]:
            valid=(z==distance)&mask
            sample=measurements[:,valid]
            r=dict(zip(("vertical_px","disparity_px","relative_depth_pct"),(quant(sample[:,:,b]) for b in range(3))))
            outcomes[f"{distance}_{name}"]=r
            print(distance,name,"P95",*[round(e["p95"],4) for e in r.values()],flush=True)
    need(fixed(d/"fit.json")==m["proof"]["fit_sha256"] and pad.read(d.name)[-1]==receipts,"drift")
    p=OUT/("sensitivity_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    cp.save(p,dict(profile=key,fit_sha256=m["proof"]["fit_sha256"],train_counts=hist,
        training_only=True,synthetic_rays=True,accuracy_test=False,pitch_mm=ref["square_mm"],
        fits=estimates,results=outcomes,source=fixed(Path(__file__))))
    print(p.name)
if __name__=="__main__":main(sys.argv[1])
