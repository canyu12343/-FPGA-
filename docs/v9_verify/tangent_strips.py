"""Ablation of height initialization. No nominal camera orientation or object size in either branch."""
from quality_bank import *
from panel_trial import paired,scene,entry,stats,DIGEST,hashes as base
from metrology_v9 import support_after_update
import outline_statistics_v9 as optics
from rigid_kernels_v9 import project_jacobian
import argparse
HERE=Path(__file__).resolve()


def hashes():return {**base(),HERE.relative_to(ROOT).as_posix():sha(HERE)}


def estimate(images,q6,c,cam,p):
    if "q" not in p:return dict(error=p["error"])
    q,params=scene(p,cam)
    proof=p["data"]
    dy=proof["support"]["shift_y_px"]
    def prepare(im,uv,eye):
        offset=np.r_[0.,eye*dy]
        data=optics.prepare(im,uv+offset)
        data["points"]=data["points"].astype(float)-offset
        return data
    try:
        q1,fit=optics.refine(images,q,*params,patch_model=prepare,numeric="analytic")
        for e in (0,1):
            uv=project_jacobian(q1,*params,e)[0]+[0.,e*dy]
            if np.any(uv<3.) or np.any(uv>np.array(q6.shape[::-1])-4):raise ValueError("clipped_solution")
        observed=support_after_update(q1,*params,q6,6,c,proof["noise"])
        return dict(q=q1.tolist(),fit=fit,observed=observed)
    except (ValueError,cv2.error,np.linalg.LinAlgError) as e:return dict(error=str(e))


def audit(bank):
    if bank["sources"]!=hashes() or bank["input"]!=DIGEST or len(bank["rows"])!=360:raise ValueError("wrong inputs")
    for (item,m,t),r in zip(paired(),bank["rows"],strict=True):
        if r!=entry(item,m,r["local"]["prediction"]):raise ValueError("changed results")
    if stats(bank["rows"])!=bank["summary"]:raise ValueError("summary changed")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check")
    a=cli.parse_args()
    cv2.setNumThreads(1)
    if a.check:
        path=Path(a.check)
        bank=json.loads(path.read_bytes())
        audit(bank)
    else:
        path=OUT/("tangent_strips_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        hs=hashes()
        rows=[]
        for item,m,p in paired():
            data=raster(item)
            pred=estimate(data[:2],*data[2:],item["cam"],p)
            rows.append(entry(item,m,pred))
            if len(rows)%40==0:print(datetime.now(),len(rows),flush=True)
        bank=dict(train_only=True,field_verified=False,station_policy_changed=False,
                  sources=hs,input=DIGEST,rows=rows,summary=stats(rows))
        audit(bank)
        save(path,bank)
    print("PASS edge restarts",path,sha(path))
    for k in ("near_vga","photo","texture","far_vga","carton","white","all"):print(k,bank["summary"][k])

