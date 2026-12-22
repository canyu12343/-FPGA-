"""Cross-session check of relative vertical alignment, without object labels.

Compare an estimated field with different exposures, poses and a separate
capture session. No input, camera, source frame or map is changed. The
numerical counterfactual is not a rematch by the chip.
"""
from dataclasses import asdict
from pathlib import Path
from dev_pixels import ROOT,RESULTS,cv2,np,sha,stamp,store,require,get
from geometry_v11.quality import epipolar_field as ep,metric_rays
import calibration_envelope as train
import studio_archive as archive
from development_bench import jp,path,JOINT_PRED,JOINT_SHA


def optics(maps):
    """Invert the actual Q12.4 maps on the existing training poses only."""
    _,pts,_=train.load()
    table,_=metric_rays.raw_pixels(maps)
    eyes=[]
    valid=[]
    for eye,(raw,ok) in enumerate(table):
        dest=pts[:,eye].reshape(-1,2)
        xy=dest.copy()
        for _ in range(14):
            xy=np.clip(xy,[1.,1.],[637.,477.])
            xy+=dest-metric_rays.interpolate(raw,xy)
        pos=np.clip(xy,[1.,1.],[637.,477.])
        residual=abs(dest-metric_rays.interpolate(raw,pos)).max(axis=1)
        valid.append((residual<.001)&(metric_rays.interpolate(ok[:,:,None].astype(float),pos)[:,0]>.9999))
        eyes.append(pos)
    k=valid[0]&valid[1]
    require(k.sum()>54*22,"missing views")
    a,b=[e[k] for e in eyes]
    return np.column_stack([b[:,0],a[:,1],b[:,1]-a[:,1],b[:,1]-a[:,1],
                            np.zeros(len(a)),a[:,0]-b[:,0],np.ones(len(a))])


def frames():
    require(sha(path(JOINT_PRED))==JOINT_SHA,"sealed reference")
    roster=get(path(JOINT_PRED))["rows"]
    seen=set()
    for i,group in enumerate((archive.EARLY,archive.SESSION)):
        for split in ("empty_ref","dev_tune"):
            for key,seq,cam in archive.bursts(archive.session(group),split):
                digest=jp.previous.first.data_hash(seq)
                require(key not in seen and digest==roster[key]["sensor_sha256"],"data binding")
                seen.add(key)
                yield i,digest,seq
    require(len(seen)==27 and seen==set(roster),"missing group")


def stats(t,model=None,col=2):
    if not len(t):return None
    error=t[:,col].copy()
    if model is not None:error-=model.at(t[:,:2])
    return np.array([np.median(error),np.median(abs(error)),np.percentile(abs(error),90)])


def compare(rows,model):
    good=[v for v in rows if len(v)>=6]
    require(good,"no evaluation support")
    info={}
    for tag,c in (("contrast",2),("flow",3)):
        base=np.stack([stats(x,None,c) for x in good])
        after=np.stack([stats(x,model,c) for x in good])
        info[tag]=dict(original=np.median(base,axis=0).tolist(),predict=np.median(after,axis=0).tolist(),
                       gain=int((after[:,1]<base[:,1]).sum()),worst=float(max(after[:,1]-base[:,1])))
    return dict(valid=len(good),total=len(rows),points=sum(map(len,good)),**info)


def versions():
    return {p.relative_to(ROOT).as_posix():sha(p) for p in [Path(__file__),
                 *[Path(k.__file__) for k in (ep,metric_rays,train,archive)]]}


def run():
    cv2.setNumThreads(1)
    version=versions()
    _,cam,maps,anchor=archive.station()
    require(anchor==train.DIGEST,"profile mismatch")
    ref=optics(maps)
    shots={0:[],1:[]}
    info=[]
    for batch,tag,seq in frames():
        s=[ep.rows(seq[k]) for k in (0,7)]
        shots[batch].append(s)
        info.append(dict(index=len(info),group=batch,source=tag,rays=[len(t) for t in s]))
    print("poses",len(ref),stats(ref),flush=True)
    print("bursts",[q["rays"][0] for q in info],flush=True)
    results=[]
    for j,h in shots.items():
        for degree in (1,3,6):
            first=[u for u,v in h]
            model=ep.estimate(first,degree)
            r=compare([v for u,v in shots[1-j]],model)
            c=compare([ref],model)
            results.append(dict(group=j,terms=degree,model=asdict(model),peak=model.extent(),
                           repeat=compare([v for u,v in h],model),other=r,train_corners=c))
            print("fit",j,degree,len(h),model.tiles,"terms",np.round(model.coefficients,4),"peak",round(model.extent(),3))
            for label,line in (("other",r["contrast"]),("flow",r["flow"]),("poses",c["contrast"])):
                print(label,np.round(line["original"],4),np.round(line["predict"],4),line["gain"],flush=True)
    require(version==versions(),"changed program")
    record=RESULTS/("row_transfer_"+stamp()+".json")
    print(record.name,store(record,dict(results=results,source=version,input_metadata=info,
                                       development_only=True,board_change=False,calibration=anchor)))


if __name__=="__main__":
    run()
