"""Order-balanced paired observation check on independently matched inputs."""
import argparse
import gc
import json
from time import perf_counter

import trial
from camera import B_SHORT,FOCAL,LEVELS,burst,cases,np
from geometry_v11.v21 import split_search
from geometry_v11.v21.turn_desk import search


def record(fn,frames,cam):
    start = perf_counter()
    reply = search.solve(fn,frames,cam,None)
    elapsed = 1.e3*(perf_counter()-start)
    cue = reply['cue']
    metadata = (reply['reason'],reply['follow'],cue[1] if cue else None)
    corners = () if cue is None else tuple(cue[0].ravel())
    return (reply['model'],metadata,corners),elapsed


def paired(frames,cam,engine,reverse):
    times,results,trace = {},{},{}
    jobs = [('reference',search.profile),
            ('split',lambda f,c:engine.solve(f,c,trace))]
    for name,fn in jobs[::(-1 if reverse else 1)]:
        results[name],times[name] = record(fn,frames,cam)
    (old,m1,c1),(new,m2,c2) = [results[k] for k in ('reference','split')]
    assert m1==m2 and c1==c2 and (old is None)==(new is None),'different_decision'
    if old is not None:
        for key in ('corners','dims','rig_range_mm','volume_cm3','method'):
            assert np.array_equal(old[key],new[key]),'different_geometry_'+key
    return old,m1[0],{k:round(v,3) for k,v in times.items()},trace


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--width',choices=tuple(FOCAL),type=int,required=True)
    parser.add_argument('--profile',choices=('ideal','stereo'),default='stereo')
    args = parser.parse_args()
    trial.start()
    with split_search.Session() as engine:
        for index,item in enumerate(cases()):
            frames,cam,gt = burst(item,args.width,args.profile,B_SHORT)
            model,reason,times,cost = paired(frames,cam,engine,index%2)
            report = trial.grade(model,gt,LEVELS[item.distance])
            print(json.dumps(dict(simulated=True,width=args.width,case=item.seed,
                changed=False,reason=reason,times=times,trace=cost,**report,
                peak=trial.budget()),allow_nan=False),flush=True)
            del frames
            gc.collect()
