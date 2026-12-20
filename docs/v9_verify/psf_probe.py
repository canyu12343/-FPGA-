"""Development-only, post-fit PSF experiment. Solvers receive no evaluation labels."""
import argparse
import time
from dev_cache import np,ctl,json,get,sha,CACHE,OUT
from dev_reference import REF
from contour_psf_v9 import refine_psf,prepare_eye,score_eye


def gradient_check():
    rng=np.random.default_rng(345)
    uv=np.array([[15.,13.7],[64.6,11.9],[70.,73.],[21.,59.]])
    ref=rng.integers(30,95,(85,90),dtype=np.uint8)
    img=rng.integers(55,180,ref.shape,dtype=np.uint8)
    params=prepare_eye(img,ref,1.2,uv)
    cost,g,s=score_eye(params,uv,.81)
    def loss(uv,t):return score_eye(params,uv,t)[0]
    step=1.e-5
    checks=[]
    for delta in np.eye(8).reshape(8,4,2):
        checks.append((loss(uv+delta*step,.81)-loss(uv-delta*step,.81))/(2*step))
    checks.append((loss(uv,.81+step)-loss(uv,.81-step))/(2*step))
    np.testing.assert_allclose(checks,np.r_[g.ravel(),s],atol=1.e-5,rtol=1.e-5)
    print("derivatives",max(abs(checks-np.r_[g.ravel(),s])))


def run(group,method,indices=None):
    records=json.loads((CACHE/group/"cases.json").read_text())["rows"]
    prior=list(map(json.loads,(OUT/f"fit_{method}_{group}/scenes.jsonl").read_text().splitlines()))
    hashes=json.loads((REF/group/"manifest.json").read_text())["hashes"]
    ok0=ok1=0
    time_ms=[]
    for record,item in zip(records,prior):
        i=item["index"]
        if indices and i not in indices:continue
        if not item["valid"]:continue
        left,right,q,cam=get(group,record)
        cam=tuple(cam.get(k,0.) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
        f=REF/group/f"empty_{i:03d}.npy"
        assert sha(f)==hashes[f.name]
        raw=np.load(f,allow_pickle=False)
        stats=item["fit"]["reference"]
        refs=[im.astype("f")*np.float32(stat["gain"])+np.float32(stat["black"]) for im,stat in zip(raw,stats["eyes"])]
        pose=item["pose"]
        n,b=np.array(pose["plane_n"]),pose["plane_d"]
        x=np.cross(n,[1.,0.,0.])
        x/=np.linalg.norm(x)
        basis=np.column_stack((x,np.cross(n,x)))
        u=np.r_[pose["center_table_mm"],pose["yaw_rad"],pose["dims_xy_mm"],item["pred"][2]]
        start=time.perf_counter()
        try:
            v,info=refine_psf((left,right),refs,stats,u,n,b,basis,cam,item["fit"]["alignment"].get("used",False))
            flag=f'{info["steps"]:2d} {info["sigma"]:.2f} {info["reason"]} {np.round(info.get("gains") or [],1)}'
        except ValueError as e:
            v=u;flag=str(e)
        time_ms.append((time.perf_counter()-start)*1000)
        # Scoring only after the pose has been returned.
        ratio=np.r_[sorted(v[3:5],reverse=True),v[5]]/np.array(item["truth"])
        err=(np.r_[ratio,ratio.prod()]-1.)*100
        ok=max(abs(err))<{500:1.,1000:1.5,2000:2.,3000:3.}[item["z"]]
        ok0+=int(item["passed"])
        ok1+=int(ok)
        if indices or not (ok and item["passed"]):
            print(i,int(item["passed"]),int(ok),flag,np.round(err,2),flush=True)
    print(group,ok0,ok1,round(float(np.median(time_ms)),1),"ms",flush=True)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("groups",nargs="*",choices=("texture","photo","near_vga"))
    ap.add_argument("--method",default="k")
    ap.add_argument("--index",type=int,nargs="*")
    a=ap.parse_args()
    gradient_check()
    for g in a.groups:run(g,a.method,a.index)
