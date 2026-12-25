"""Leave every bilinear grid cell containing an original fit corner untouched.

The first session is a geometric development source for the second and
vice versa. Shared camera, surroundings and potentially repeated packaging
prevent this from being an independent deployment validation.
"""
import hashlib
from pathlib import Path
from dev_pixels import cv2,np,require,sha,stamp,store,RESULTS
import row_template as base
from row_template import row_grid,archive,checker,capacity


def weights(grid,poses):
    # A corner belongs to a bilinear cell only if inside the bounding box
    # of its four raw vertices. Reserve the full box, including a one-pixel
    # halo to cover integer rounding at cell edges.
    source=np.frombuffer(grid,"<i2").reshape(31,41,4)[:,:,2:]/16.
    all4=np.stack([source[j:j+30,i:i+40] for i,j in ((0,0),(1,0),(0,1),(1,1))])
    lo,hi=all4.min(0)-1.,all4.max(0)+1.
    block=np.zeros((30,40),bool)
    for frame in poses[:,1]:
        block |= (((frame>=lo[:,:,None,:])&(frame<=hi[:,:,None,:])).all(3)).any(2)
    clear=np.ones(source.shape[:2],"u1")
    for j in (0,1):
        for i in (0,1):
            clear[j:j+30,i:i+40]&=~block
    gap=cv2.distanceTransform(clear,cv2.DIST_L2,cv2.DIST_MASK_PRECISE)
    return np.minimum(gap/3.,1.)


def maps(grid,approved,poses,held):
    require(held in (0,1),"session")
    train=[np.array(t["cells"]).reshape(-1,7) for t in approved if t["session"]!=held]
    taper=weights(grid,poses)
    results={"zero":grid}
    err,valid=base.corner_test(poses,grid)
    for name in base.MODELS[1:]:
        offset=row_grid.fit(train,name)*taper
        updated=row_grid.corrected(grid,offset)
        value,good=base.corner_test(poses,updated)
        require(np.array_equal(valid,good) and np.max(abs(err-value))<1.e-8,"moved a fit corner")
        results[name]=updated
    return results


def signature():
    return dict(base.hashes(),shield=sha(Path(__file__)))


def score(examples):
    rows={k:[] for k in base.MODELS}
    n=0
    for entry in examples:
        areas=[]
        for method in base.MODELS:
            a=np.array(entry["cases"][method]["tiles"],float).reshape(-1,6)
            n+=len(a)
            areas.append({int(i):np.median(a[a[:,0]==i,4]) for i in np.unique(a[:,0])})
        common=sorted(set.intersection(*(set(a) for a in areas)))
        for method,group in zip(base.MODELS,areas,strict=True):
            rows[method].extend((i,group[i]) for i in common)
    results={}
    for method,pairs in rows.items():
        cells=np.array(pairs)
        values=cells[:,1]
        batch=[item["cases"][method] for item in examples]
        lk=np.array([x["lk_joint"]["error"] for x in batch if x["lk_joint"]["n"]>=10])
        coverage=sum(len(x["tiles"]) for x in batch)
        results[method]=dict(common=base.summaries(values),
             lower=base.summaries(values[cells[:,0]>=24]),all_tiles=coverage,
             lk_median=np.median(lk,axis=0).tolist(),
             lk_features=sum(x["lk_full"]["n"] for x in batch),
             lk_paired=sum(x["lk_joint"]["n"] for x in batch))
        print(method,coverage,"all",np.round(results[method]["common"]["error"],4),
              "bottom",np.round(results[method]["lower"]["error"],4),
              "feature",np.round(results[method]["lk_median"],4),flush=True)
    require(n>0,"no tiles")
    return results


def evaluate():
    cv2.setNumThreads(1)
    before=signature()
    initial,approved=base.previous()
    _,poses,_=checker.load()
    packages=[]
    for i,station in enumerate((archive.EARLY,archive.SESSION)):
        grids=maps(initial,approved,poses,i)
        checks={}
        for kind,m in grids.items():
            delta=(np.frombuffer(m,"<i2").astype(int)-np.frombuffer(initial,"<i2")).reshape(-1,4)
            checks[kind]=dict(sha=hashlib.sha256(m).hexdigest(),
                       vertices=int(np.any(delta!=0,axis=1).sum()),peak=np.max(abs(delta),0).tolist())
            print("cross",i,kind,checks[kind]["vertices"],checks[kind]["peak"],flush=True)
        records=[]
        observed=set()
        for split in ("empty_ref","dev_tune"):
            for key,frames,cam in archive.bursts(archive.session(station),split):
                capacity()
                require(key not in observed,"repeat")
                observed.add(key)
                records.append(dict(ref=key,cases=base.compare(frames,grids)))
                if not len(records)%3:print("acquired",i,len(records),flush=True)
        require(observed=={e["ref"] for e in approved if e["session"]==i},"split")
        packages.append(dict(session=i,grid=checks,records=records,score=score(records)))
    require(before==signature(),"source changed")
    dst=RESULTS/("anchor_grid_"+stamp()+".json")
    print(dst.name,store(dst,dict(versions=before,origin=base.SEAL,fit=checker.DIGEST,
             development=True,adjusted_firmware=False,packages=packages)))


if __name__=="__main__":evaluate()
