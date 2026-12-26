"""Do the existing phase injections move the independent row instrument?

Read-only E98 matching-core results. The four waveforms cover all 64
horizontal Q6 phases and both signs of vertical error. No unseen data.
"""
import argparse
from pathlib import Path
from dev_pixels import cv2,np,require,get,store,stamp,RESULTS,sha
import metric_pair_check as refs
import metric_trial
from metric_trial import trial_path,CODE
from geometry_v11.quality import row_error as probe


def verify(build):
    """Resolve exactly three relocated inputs of the original E98 phase test.

    The metric driver is itself pinned. Do not edit the file or lock manifest,
    or substitute paths for any other run. Verify every input before and after.
    """
    digest = sha(build/"lock.json")
    if digest != "57c071d3d448c0b28268423dd52701b4c38ff795229c37e4a1424747cdb9916d":
        return metric_trial.verify(build)
    here = Path(metric_trial.__file__).resolve().parent
    root = metric_trial.ROOT
    moves = {Path("docs/v11_verify")/name: here/name
             for name in ("tb_metric_core.sv","metric_core.cpp","build_metric.ps1")}
    relocated = set()
    for row in get(build/"lock.json")["entries"]:
        key = Path(row["file"])
        path = moves.get(key,root/key)
        require(path.resolve()==path and path.is_relative_to(root) and path.is_file()
                and sha(path)==row["sha"].lower(),"changed "+path.name)
        if key in moves:
            relocated.add(key)
    require(relocated==set(moves) and sha(build/"lock.json")==digest,"unexpected E98 lock")
    return dict(inputs=digest,driver=sha(Path(metric_trial.__file__)),
                renderer=sha(here/"bench_off_floor.py"),exposure=sha(here/"test_automatic.py"))


def artificial():
    rng=np.random.default_rng(310267)
    src=cv2.GaussianBlur(rng.normal(115.,78.,(480,640)).astype("f"),(5,5),1.)
    left=np.clip(np.rint(src),5,245).astype("u1")
    y,x=np.mgrid[:480,:640].astype("f")
    c=np.full(left.shape,195,'u1')
    q=np.full(left.shape,1184,'<u2')
    # Known, spatially varying offset. Right samples the image at y-delta.
    shift=.15+.50*(x-320.)/320.-.23*(y-240.)/240.
    image=cv2.remap(src,x+18.5,y-shift,cv2.INTER_CUBIC,borderMode=cv2.BORDER_REFLECT)
    right=np.clip(np.rint(19.+.78*image),5,245).astype('u1')
    obs=probe.estimate(left,right,q,c)
    a,b,v=obs[:,:3].T
    error=v-(.15+.50*(a-320.)/320.-.23*(b-240.)/240.)
    stats=np.percentile(abs(error),[50,90,99])
    print("analytic",len(v),"median p90 p99",np.round(stats,4))
    require(len(v)>1200 and stats[0]<.045 and stats[1]<.095,"affine distortion")
    flat=np.full_like(left,100)
    bars=(128+80*np.sin(x*.48)).astype('u1')
    vectors=((flat,flat,q,c),(bars,np.roll(bars,-18,axis=1),q,c),
             (left,right,q,c*0),(left,right,q*0,c),(left,np.flip(right,0),q,c))
    for i,image in enumerate(vectors):
        sample=probe.estimate(*image)
        require(not len(probe.cells(sample)),"invented row evidence "+str(i))
    return stats.tolist()


def test(build):
    cv2.setNumThreads(1)
    analytic=artificial()
    p=RESULTS/refs.PREVIOUS
    require(sha(p)==refs.DIGEST,"phase manifest")
    meta=get(p)
    version=verify(build)
    require(meta["rtl"]==version and meta["synthetic"] and not meta["live"],"trial")
    folder=build/meta["run"]
    require(folder.resolve().parent==build.resolve(),"folder")
    sig={p.name:sha(p) for p in (Path(__file__),Path(probe.__file__))}
    summary={}
    for group,table in meta["groups"].items():
        src=folder/group
        require(sha(src/"eyes.bin")==table["eyes"] and sha(src/"codes.bin")==table["codes"],"binary")
        codes=np.fromfile(src/"codes.bin",CODE).reshape(8,480,640)
        eyes=np.fromfile(src/"eyes.bin","u1").reshape(8,480,640,2)
        out=[]
        for eye,a in zip(eyes,codes,strict=True):
            rows=probe.estimate(eye[:,:,0],eye[:,:,1],a["disp_q"],a["conf"])
            cells=probe.cells(rows)
            require(len(cells)>26,"too few phase observations")
            out.append([len(rows),len(cells),*np.percentile(cells[:,4],[10,50,90]).tolist()])
        med=np.array(out)[:,3]
        truth=np.tile([.45,-.45],4) if group=="vertical" else np.zeros(8)
        err=float(max(abs(med-truth)))
        print(group,np.round(med,4),"maximum",round(err,5))
        summary[group]=dict(frames=out,maximum=err)
    dst=RESULTS/("row_injection_"+stamp()+".json")
    print(dst.name,store(dst,dict(sensor=False,phase=refs.DIGEST,code=sig,results=summary,
                               model=analytic,software_depth=False)))
    require(verify(build)==version and sig[Path(probe.__file__).name]==sha(Path(probe.__file__)),"drift")
    require(all(v["maximum"]<(.055 if k=="vertical" else .027) for k,v in summary.items()),"row bias")
    print("PASS independent vertical offsets")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    test(trial_path(p.parse_args().build))
