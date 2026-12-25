"""Fault-inject the admission check on camera-free RTL cases, without recoding Q6.

The pixels affected by an injection are NOT rematched. This isolates the
motion veto and the effect of removing support from the floor fit. It is
not end-to-end evidence about how moving pixels change SGM propagation.
No injected result may become a camera measurement or a production setting.
"""
import argparse
from pathlib import Path
from dev_pixels import np,require
from geometry_v11 import measure,grid_cache
from geometry_v11.quality import stationary_hull as gate
from handling_trial import resolve,trial_path
from test_scoped_motion import grid
import experimental_cases as exp

NAMES=("clean","strict","outside","touch")
TITLE="motion_admission"


def files():
    return [Path(__file__),Path(__file__).with_name("test_scoped_motion.py"),Path(gate.__file__),
            Path(gate.movement.__file__),grid_cache.SOURCE,grid_cache.MODULE,grid_cache.STAMP]


def inject(raw,x,y):
    # One isolated transient at t=2. Force a visible contrast without labels.
    out=list(raw)
    new=out[2].copy()
    out[2]=new
    for eye,shift in (("left",0),("right",-8)):
        u=int(np.clip(x+shift,9,630))
        v=int(np.clip(y,9,470))
        for name in (eye,"raw_"+eye):
            patch=new[name][v-8:v+9,u-8:u+9]
            patch[:]=0 if np.mean(patch)>127 else 255
    new.flags.writeable=False
    return out


def read(images,cam,rays,local):
    trace={}
    try:
        trial=gate.nominate(images,cam,rays,trace,local=local)
        trace["phase"]="proposal"
        answer=trial.proposal
    except measure.NUMERIC as err:
        answer=dict(reason=str(err)[:72])
    return dict(answer,diagnostic=trace)


def engine(rays):
    def run(raw,cam):
        clean=read(raw,cam,rays,False)
        remote=inject(raw,62,42)
        strict=read(remote,cam,rays,False)
        require(strict.get("reason")=="moved_surface","strict gate bypassed")
        outside=read(remote,cam,rays,True)
        # Use an auto-detected hull solely to place the adversarial patch.
        # A sample without a clean proposal has no nominated target.
        if "dims" in clean:
            x,y=np.rint(np.mean(clean["left"],axis=0)).astype(int)
            touch=read(inject(raw,x,y),cam,rays,True)
        else:touch=dict(reason="no_clean_proposal")
        return dict(clean=clean,strict=strict,outside=outside,touch=touch)
    return run


def run(build,handling):
    folder=resolve(trial_path(build),handling)
    fit=engine(gate.movement.Rays(grid()))
    results=exp.run(folder,TITLE,NAMES,fit,files())
    summary=exp.score(folder,files(),*results,("clean","outside"))
    require(not summary["touch"]["negative"] and not summary["touch"]["counts"].get("all_seen"),
            "motion within recovered target")
    print("PASS controls at admission only, no propagated SGM or future checks")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("metric")
    p.add_argument("handling")
    a=p.parse_args()
    run(a.metric,a.handling)
