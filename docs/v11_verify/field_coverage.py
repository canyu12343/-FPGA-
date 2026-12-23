"""Spatial coverage of the sealed installed training poses. No unseen pose is opened."""
from pathlib import Path
from collections import Counter
from calibration_envelope import DIGEST,load
from dev_pixels import ROOT,RESULTS,stamp,sha,store,np,cv2
from geometry_v11.quality import target_grid as grid


def stats(batch):
    centers=batch.mean(1)
    return dict(corners=int(batch.size//2),positions=len(batch),
                center_y=np.percentile(centers[:,1],[0,50,100]).tolist(),
                pixel_y=np.percentile(batch[:,:,1],[0,50,100]).tolist(),
                center_lower=int(np.sum(centers[:,1]>=240.)),
                corners_lower=int(np.sum(batch[:,:,1]>=240.)),
                corners_y300=int(np.sum(batch[:,:,1]>=300.)))


def evaluate(f,s):
    pitch=int(f["square_mm"])
    a=np.array(f["P1"])
    q=np.array(f["P2"])
    cam=dict(fx=a[0,0],fy=a[1,1],cx=a[0,2],cy=a[1,2],d_cx=a[0,2]-q[0,2],
             baseline_mm=-q[0,3]/a[0,0])
    def rectify(pair):
        return np.stack([cv2.undistortPointsIter(np.ascontiguousarray(pts).reshape(-1,1,2),
            np.array(f["K"+eye]),np.array(f["D"+eye]),np.array(f["R"+eye]),np.array(f["P"+eye]),
            (3,20,1.e-8)).reshape(54,2) for eye,pts in zip(("1","2"),pair,strict=True)])
    virtual=np.stack([rectify(raw) for raw in s])
    samples=[]
    errors=Counter()
    for raw,pts in zip(s,virtual,strict=True):
        try:
            clean=np.stack([grid.canonical(eye) for eye in raw])
            report,_,_=grid.check_corners(pts,cam,pitch)
            samples.append(grid.Observation(clean,report))
        except ValueError as exc:errors[str(exc)]+=1
    return dict(raw=[stats(s[:,i]) for i in (0,1)],virtual=[stats(virtual[:,i]) for i in (0,1)],
                coverage=grid.coverage(samples),rejected=dict(errors),square_mm=pitch,
                rect_center_y_kept=stats(np.stack([r.report["center_px"] for r in samples])[:,None,:])["center_y"]
                    if samples else [])


def run():
    cv2.setNumThreads(1)
    f,s,_=load()
    note=evaluate(f,s)
    dest=RESULTS/("field_coverage_"+stamp()+".json")
    code=[Path(__file__),Path(__file__).with_name("calibration_envelope.py"),Path(grid.__file__)]
    store(dest,dict(note,split="fit",input_sha=DIGEST,files={p.relative_to(ROOT).as_posix():sha(p) for p in code},
                    raw_corner_arrays_saved=False,images_saved=False,changes_camera=False))
    print(dest.name,sha(dest),note["coverage"],note["rejected"])
    for row in note["raw"]:print(row)


if __name__=="__main__":run()
