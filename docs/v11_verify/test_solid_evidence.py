"""Numerical controls for directional exterior evidence and release parity."""
from pathlib import Path
import argparse
from dev_pixels import require,np,cv2
from geometry_v11 import measure
from geometry_v11.quality import solid_evidence as se,visibility
from geometry_v11.studio import automatic
from geometry_v11.joint import current
from test_automatic import fixture
from metric_trial import trial_path
import room_verify


def test():
    cv2.setNumThreads(1)
    for z,h,l,w,tilt in [(750.,140.,220.,100.,.33),(1220.,166.,305.,118.,.23),
                         (2100.,255.,400.,157.,.17),(3000.,333.,510.,248.,.12)]:
        chart,model,eyes,disp=fixture(z,h,l,w,tilt)
        cam=chart.cam
        eyes=tuple(f.astype("u1") for f in eyes)
        valid=disp>0
        code=np.where(valid,np.rint(64.*disp),65535).astype("u2")
        refit=current.Refit(chart,eyes,code,valid,model)
        proof=se.check(model,cam,eyes,(code,valid))
        require(proof==se.check(model,cam,eyes,(code,valid),refit=refit),"engines differ")
        # A flat near sheet certainly contradicts the complete isolated outline.
        # No contrast or visibility evidence is invented inside the model.
        sheet=np.where(valid,code,int(64.*disp.max())+80).astype("u2")
        supporting=sheet<65535
        x=np.arange(sheet.shape[1])
        center=int(np.median(np.nonzero(valid)[1]))
        for mask in (x<center,x>=center):
            allowed=valid|mask
            bands=se.outside(model,cam,(sheet,allowed))
            require(sum(int(r["continues"]) for r in bands)==1,"one neighbour")
        full=se.examine(model,cam,eyes,(sheet,supporting))
        require(not full["clear"] and min(min(r["near"]) for r in full["bands"])>.95,"two neighbours")
        for action,expected in [
            (lambda:se.check(model,cam,eyes,(sheet,supporting)),"object_continues"),
            (lambda:se.outside(model,cam,(sheet,supporting)),"object_continues"),
            (lambda:se.check(dict(model,method="top"),cam,eyes,(code,valid),refit=refit),"unrelated_refit"),
            (lambda:se.outside(model,cam,(code,valid[:-1])),"missing_native_evidence")]:
            try:action()
            except measure.NUMERIC as exc:require(str(exc)==expected,"unexpected veto")
            else:raise AssertionError(expected)
    print("PASS four ranges, two flanks, isolated neighbours, dimensions, identity, static/stream parity")


def guarded(raw,cam):
    return automatic.guarded(raw,cam,accelerated=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--room",nargs=2)
    args=p.parse_args()
    test()
    if args.room:
        build,trial=args.room
        room_verify.run(trial_path(build),trial,guarded,
                        [Path(__file__),Path(se.__file__),Path(visibility.__file__),
                         Path(automatic.__file__)],"isolated")
