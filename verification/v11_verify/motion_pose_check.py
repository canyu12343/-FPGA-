"""Retest the same unlabelled E95 exposure pairs with two-face XYZ guards."""
from pathlib import Path
import argparse
import time
from dev_pixels import require, sha, get, store, cv2, np, stamp
from geometry_v11.joint import pose_witness
from geometry_v11 import measure
from geometry_v11.optics import native
import motion_course as course
from motion_course_score import marker


def trial(receipt):
    cv2.setNumThreads(1)
    require(native.connect(),"accelerator")
    initial=course.OUT/receipt
    prior=marker(initial)
    out=[]
    for i,(fingerprint,raw,cam) in enumerate(course.course()):
        row=prior["rows"][i]
        require(fingerprint==row["receipt"] and cam==row["cam"],"different experiment")
        groups=[]
        for beginning,end in ((8,16),(32,40)):
            name="initial" if beginning==8 else "rest"
            baseline=row[name]
            if "xyz" not in baseline:
                groups.append(dict(reason="no_initialization",rows=[]))
                continue
            engine,shape=course.estimate(raw[beginning:end],cam)
            require(engine is not None and np.allclose(baseline["xyz"],shape["xyz"]) and
                    np.allclose(baseline["dims"],shape["dims"]),"unstable initial evidence")
            state=None
            try:
                follower=pose_witness.Position(engine,shape,measure.planes(raw[end-1]))
            except measure.NUMERIC as ex:
                state=str(ex)[:60]
            sequence=[]
            for j in range(end,len(raw)):
                if state:break
                t=time.perf_counter()
                try:
                    current=follower.advance(measure.planes(raw[j]))
                except measure.NUMERIC as ex:
                    state=str(ex)[:60]
                    require(follower.failed,"still active")
                    sequence.append(dict(index=j,reason=state))
                    break
                ms=(time.perf_counter()-t)*1e3
                require(current["position_only"] and "dims" not in current and
                        current["inherited_dimensions"] and not current["accuracy_verified"],"wrong role")
                if beginning==8:
                    previous=row["pairs"][j-16]["track"]
                    require(np.allclose(previous["xyz"],current["xyz"]),"pose changed")
                sequence.append(dict(current,index=j,ms=ms))
            groups.append(dict(reason=state,rows=sequence))
        print(i,*[(sum("xyz" in x for x in g["rows"]),g["reason"]) for g in groups],flush=True)
        out.append(groups)
    dest=course.OUT/("pose_course_"+stamp()+".json")
    require(dest.resolve()==dest and not dest.exists(),"output")
    store(dest,dict(parent=sha(initial),profiles=out,seed_file=receipt,synthetic=True,development_only=True,
                    driver=sha(Path(__file__)),algorithm=sha(Path(pose_witness.__file__))))
    print(dest.name,sha(dest))


if __name__=="__main__":
    args=argparse.ArgumentParser()
    args.add_argument("receipt")
    trial(args.parse_args().receipt)
