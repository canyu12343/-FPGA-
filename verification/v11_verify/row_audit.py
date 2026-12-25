"""Development-only vertical error survey. No image or dimension output.

Two instrument sessions, including empty rooms. Fit on one session and
evaluate on the other in both directions. Same-scene repetitions are
collapsed by cell. A camera may have moved between sessions.
"""
from pathlib import Path
from dev_pixels import cv2,np,require,sha,stamp,store,RESULTS
import studio_archive as archive
from geometry_v11.quality import row_error as rows
from handling_trial import capacity


def columns(x,y):
    a,b=(x-320.)/320.,(y-240.)/240.
    return np.column_stack((np.ones_like(a),a,b,a*a,a*b,b*b))


def pack(samples):
    # Keep full tile-level numeric diagnostics, never preserve source images.
    summed={}
    for k in range(48):
        values=samples[samples[:,0]==k]
        if len(values)<4:continue
        m=np.median(values,axis=0)
        summed[k]=[k,len(values),*m[2:],
               float(np.median(abs(values[:,4]-m[4])))]
    return np.array(list(summed.values()),dtype=float).reshape(-1,7)


def extract(frames):
    records=[]
    total=0
    for i,f in enumerate(frames):
        phase=((i%4)*3,(i*5)%12)
        found=rows.estimate(f["left"],f["right"],f["disp_q"],f["conf"],phase)
        total+=len(found)
        records.append(rows.cells(found))
    return pack(np.vstack(records)),total


def fit(samples,n):
    # One burst contributes at most one observation per cell.
    y=np.concatenate([a[:,4] for a in samples])
    x=np.vstack([columns(a[:,2],a[:,3]) for a in samples])[:,:n]
    base=np.concatenate([np.full(len(a),1./np.sqrt(max(1,len(a)))) for a in samples])
    if not n:return np.zeros(6)
    coef=np.zeros(6)
    weight=base
    for _ in range(6):
        b,_,rank,_=np.linalg.lstsq(weight[:,None]*x,y*weight,rcond=None)
        require(rank==n,"degenerate samples")
        weight=base/np.sqrt(1.+((y-x@b)/.09)**2)
    coef[:n]=b
    return coef


def report(samples,coef):
    a=np.vstack(samples)
    e=a[:,4]-columns(a[:,2],a[:,3])@coef
    # Fixed grid at cell centres also exposes extrapolation risk.
    x,y=np.meshgrid(np.arange(40,640,80),np.arange(40,480,80))
    pred=columns(x.ravel(),y.ravel())@coef
    return dict(count=len(a),absolute=np.percentile(abs(e),[50,90,95,99]).tolist(),
             signed=np.percentile(e,[5,50,95]).tolist(),
             field_span=[float(pred.min()),float(pred.max())],
             coefficients=coef.tolist())


def inspect(samples):
    assert len(samples)==2
    print("units px. signed = right rectified feature Y minus left Y.")
    stats={}
    for test in (0,1):
        hold=samples[test]
        merged=np.vstack(hold)
        print("batch",test,len(hold),len(merged),"tiles",len(np.unique(merged[:,0])))
        for n in (0,1,3,6):
            coeff=fit(samples[1-test],n)
            summary=report(hold,coeff)
            stats[str(test)+"_"+str(n)]=summary
            print("cross",test,n,"dy",np.round(summary["signed"],4),
                    "abs",np.round(summary["absolute"],4),"model",np.round(coeff,4))
        present=[]
        for k in range(48):
            candidates=merged[merged[:,0]==k]
            present.append(float(np.median(candidates[:,4])) if len(candidates)>=3 else np.nan)
        print("grid",test,"\n",np.round(np.reshape(present,(6,8)),3))
    return stats


def sources():
    return {p.name:sha(p) for p in (Path(__file__),Path(rows.__file__),Path(archive.__file__))}


def test():
    cv2.setNumThreads(1)
    before=sources()
    unique=set()
    records=[]
    samples=[]
    for i,session in enumerate((archive.EARLY,archive.SESSION)):
        trial=[]
        for split in ("empty_ref","dev_tune"):
            g=archive.bursts(archive.session(session),split)
            for key,frames,cam in g:
                capacity()
                require(len(frames)==8 and key not in unique,"exposures")
                unique.add(key)
                data,n=extract(frames)
                trial.append(data)
                records.append(dict(session=i,ref=key,empty=split=="empty_ref",
                        area=len(data),samples=n,cells=data.tolist()))
                print("acquired",len(records),n,"cells",len(data),flush=True)
        samples.append(trial)
    require(len(records)==27 and sum(i["empty"] for i in records)==6,"roster")
    summary=inspect(samples)
    require(sources()==before,"drift")
    path=RESULTS/("row_alignment_"+stamp()+".json")
    print(path.name,store(path,dict(development=True,sensor="E97",live=False,updates=False,
                       baseline=archive.PROOF,inputs=records,versions=before,statistics=summary)))


if __name__=="__main__":test()
