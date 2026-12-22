"""Localise which independent geometric tests veto a proposed box.

Re-run the proposal stages for unmatched views. No measured length, ruler
distance or object identifier enters the proposal, veto or ranking logic.
"""
from collections import Counter
import argparse
from dev_pixels import cv2,np,require,get,sha
from development_bench import path,JOINT_PRED,JOINT_SHA,jp
from geometry_v11 import field_corner,field_face,field_lid as lid,field_solve,measure,burst
from geometry_v11.panels import need
from geometry_v11.joint import facets,uprights
from geometry_v11.optics import native,bootstrap,rim as fast,support
from geometry_v11.field_lab import rim,top


def roof(chart,ev):
    q,valid=ev.observed
    v,u=np.nonzero(valid)
    need(len(u)>=64,"no_stable_samples")
    x,y,a=chart.chart(np.column_stack([u,v]),q[v,u]/64.)
    rise=chart.h*a/chart.B-y
    cloud=field_corner.Cloud(x,y,a,rise).select((rise>7.)&(y>0.)&(a>0.))
    counts=Counter()
    example=None
    def proposal(line):
        peaks=field_face.horizontals(chart,ev.eyes,line)
        h=line.height
        contacts=[(v,s) for v,s in peaks if abs(v)<.09*h and s>1.5]
        folds=[(v,s) for v,s in peaks if .75*h<v<1.32*h and s>1.5]
        need(folds and contacts,"no_bottom_and_fold")
        choices=[r for r in contacts if r[1]>=.65*contacts[0][1]]
        contact,base=min(choices,key=lambda t:abs(t[0]))
        seed=lid.Model(line,chart.h-contact,chart.h-folds[0][0],0.)
        top.extent(chart,cloud,seed)
        pixels=lid.observations(chart,cloud,seed)
        first=[rim.trace(chart,ev.eyes,seed,f,i,0.) for i,f in enumerate((seed.foot,seed.fold))]
        ends=list(rim.rear_candidates(chart,ev.eyes,line,seed.fold))
        need(ends,"no_rear_signal")
        for rear,mag in ends:
            dims=None
            try:
                model=lid.Model(line,seed.foot,seed.fold,rear)
                adjusted,proof=fast.fit(chart,ev.eyes,model,pixels,first)
                box=adjusted.box(chart)
                dims=np.round(box["dims"],1).tolist()
                lid.support(chart,cloud,adjusted)
                lid.overrun(chart,cloud,adjusted)
                top.extent(chart,cloud,adjusted)
                top.terminated(chart,ev.eyes,adjusted)
                top.roof_patch(chart,ev.observed,box)
            except measure.NUMERIC as exc:yield str(exc)[:54],dims
            else:yield "success",dims
    for line,signs in bootstrap.proposals(chart,ev.eyes,cloud):
        try:
            for code,dims in proposal(line):
                counts[code]+=1
                if dims and not example:example=(code,dims)
        except measure.NUMERIC as exc:counts[str(exc)[:54]]+=1
    return counts,example


def walls(chart,ev,frames):
    q,valid=ev.observed
    columns=uprights.accumulate(chart,q,valid)
    counts=Counter()
    usable=[]
    for row in facets.hypotheses(chart,ev.eyes,columns):
        try:
            model,info=bootstrap.evaluate(chart,q,valid,ev.eyes,columns,row)
            field_solve.witness(model["corners"],frames,chart.cam)
        except measure.NUMERIC as exc:counts[str(exc)[:54]]+=1
        else:usable.append((info["score"],model["dims"],info["flat_test"]))
    if not usable:return counts,None
    a,b,c=max(usable,key=lambda t:t[0])
    return counts,(np.round(b,1).tolist(),np.round(list(c.values()),4).tolist())


def report(i,frames,cam):
    try:
        ev=native.Evidence(frames)
        motion=burst.check([(f["raw_left"].copy(),f["raw_right"].copy()) for f in frames])
        chart,ground=support.fit(ev,cam,motion)
    except measure.NUMERIC as exc:
        print(i,"floor",str(exc),flush=True)
        return
    for mode,f in (("lid",lambda:roof(chart,ev)),("two",lambda:walls(chart,ev,frames))):
        try:
            counts,top_example=f()
            print(i,mode,dict(counts),top_example,flush=True)
        except measure.NUMERIC as exc:print(i,mode,str(exc),flush=True)


def development():
    require(sha(path(JOINT_PRED))==JOINT_SHA,"changed roster")
    data=get(path(JOINT_PRED))
    require(not data["blind_opened"] and data["development_only"],"invalid inputs")
    rows=data["rows"]
    for key,frames,cam,_ in jp.roster():
        if "dims" in rows[key]["unassisted"]:continue
        require(rows[key]["sensor_sha256"]==jp.previous.first.data_hash(frames),"exposure")
        report(sorted(rows).index(key),frames,cam)


if __name__=="__main__":
    cv2.setNumThreads(1)
    require(native.connect(),"native")
    development()
