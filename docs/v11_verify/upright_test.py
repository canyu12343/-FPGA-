"""Assess angular stereo step locations on synthetic development scenes."""
import argparse
from pathlib import Path
from dev_pixels import np,cv2,sha,require,stamp,get,store,RESULTS
from geometry_v11 import panels,field_corner,measure
from geometry_v11.joint import lines
from geometry_v11.optics import native
from handling_rig_score import table
from room_verify import pixels
from handling_trial import resolve,trial_path,capacity,rig
import zone_bench as z
import upright_observation as u


def run(folder):
    cv2.setNumThreads(1)
    require(native.connect(),"native")
    ledger=table(folder)
    def files():
        return dict(outer=z.version(folder),finder=sha(Path(u.__file__)),test=sha(Path(__file__)))
    before=files()
    rows=[]
    for i in range(rig.SIZE):
        capacity()
        raw=pixels(folder,i,0,ledger[i,0])
        b=dict(eyes=ledger[i,0]["eyes"])
        try:
            ev,c,info,regions=z.locate(raw,rig.CAM)
            lines_found=[]
            for r in regions[:2]:
                try:lines_found.append(u.match(c,ev.eyes,r))
                except measure.NUMERIC:lines_found.append([])
            b.update(normal=c.n.tolist(),height=c.h,rows=[[vars(t) for t in q] for q in lines_found])
        except measure.NUMERIC as exc:b.update(reason=str(exc)[:70])
        rows.append(b)
    require(files()==before,"changed method")
    f=RESULTS/("steps_"+stamp()+".json")
    sig=store(f,dict(versions=before,synthetic=True,rows=rows))
    print(f.name,sig,flush=True)
    return f,sig


def score(path,digest):
    require(sha(path)==digest,"changed fit")
    collection=get(path)
    stats=[]
    for i,b in enumerate(collection["rows"][:rig.N]):
        w=rig.world(i)
        if "reason" in b:
            stats.append(dict(reason=b["reason"]))
            continue
        c=field_corner.Chart((b["normal"],b["height"]),rig.CAM)
        p=w["position"]+lines.COEFFICIENTS@w["axes"]
        centers=.5*(p[1::2]+p[::2])
        u0=panels.project(centers,rig.CAM)
        x,y,q=c.chart(u0,c.F*c.B/centers[:,2])
        idx=[int(x.argmin()),int(q.argmax()),int(x.argmax())]
        a=x[idx]
        d=q[idx]
        info=[]
        for rows in b["rows"]:
            group=[]
            for l,r in zip(a,d,strict=True):
                answer=[(j+1,t["x"]-l,t["dx"]-r) for j,t in enumerate(rows)
                        if abs(t["x"]-l)<2.5]
                group.append([] if not answer else list(answer[0]))
            info.append(group)
        stats.append(dict(span=a.tolist(),q=d.tolist(),peaks=info))
    for lim in [3,6,12,18]:
        one=[s["peaks"][0] for s in stats if "peaks" in s]
        ok=np.array([[bool(item) and item[0]<=lim for item in q] for q in one],bool)
        print("limit",lim,ok.sum(0),"all",int(ok.all(1).sum()),"outline",int(ok[:,[0,2]].all(1).sum()))
    f=RESULTS/(path.stem+"_diagnostics.json")
    print(f.name,store(f,dict(prediction=digest,items=stats)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("trial")
    args=p.parse_args()
    score(*run(resolve(trial_path(args.build),args.trial)))
