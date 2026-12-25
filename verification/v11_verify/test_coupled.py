"""Adversarial pairings of TRAIN measurements plus explicit synthetic vetoes."""
from pair_admission import (cf,measurements,SINGLE,require,sha,Path,np,WORK,store,seal,Counter,m,fs)
from desk_ledger_v10 import cases
from test_bench import rejects,shape,cam
from dev_pixels import stamp


def independent(item,cam):
    data,rec,blank,fit=item
    b=cf.physical(fit["fit"],rec["table"],cam,data[0].shape)
    return cf.prepare(dict(box=b,converged=fit["stats"]["converged"]),data,cam)


def wrong_item(a,b):
    if not a[-1] or not b[-1]:return "missing"
    cam=dict(zip(m.PARAMS,a[1]["table"]["cam"],strict=True))
    require(cam==dict(zip(m.PARAMS,b[1]["table"]["cam"],strict=True)),"unexpected rig")
    try:
        x,y=(independent(v,cam) for v in (a,b))
        if fs.view_difference(x["box"],y["box"])<=10.:return "angle_difference"
        cf.joint((x,a),(y,b),cam,linked=True)
    except m.NUMERIC as e:return str(e)
    return "false_accept"


def exhaustive(source):
    """All ordered incorrect associations, within material and nominal distance."""
    counts=Counter()
    accepted=[]
    for band in (0,1):
        stream=iter(measurements(source))
        for material in ("carton","white"):
            values=[]
            for k,item in stream:
                idx=int(k[-7:-4])
                if k.startswith(material) and (idx%8)//2==2+band:
                    values.append((k,item))
                if len(values)==20:break
            require(len(values)==20,"incomplete block")
            it=iter(values)
            poses=list(zip(it,it))
            for i,((x,a),_) in enumerate(poses):
                for j,(_,(y,b)) in enumerate(poses):
                    if i==j:continue
                    reason=wrong_item(a,b)
                    counts[reason]+=1
                    if reason=="false_accept":accepted.append((x,y))
            del it,values,poses
            print(material,band,counts,flush=True)
    require(sum(counts.values())==360,"missed negative pairs")
    return dict(reasons=counts,accepts=accepted)


def crossed():
    # Pair the first view with a different parcel, retaining both
    # acquisition conditions, distance band, material, and angle.
    stream=iter(measurements(SINGLE))
    ctrl=Counter()
    for material in ("carton","white"):
        prev=None
        for i in range(10):
            ((k,a),(_,b),(_,c),(_,d))=[next(stream) for _ in range(4)]
            require(k==material+"_%03d.npz"%(8*i+4),"camera order")
            if prev is None:first=(b,d)
            else:
                ctrl[wrong_item(prev[0],b)]+=1
                ctrl[wrong_item(prev[1],d)]+=1
            prev=(a,c)
        ctrl[wrong_item(prev[0],first[0])]+=1
        ctrl[wrong_item(prev[1],first[1])]+=1
        print(material,ctrl,flush=True)
    require(sum(ctrl.values())==40,"wrong sample count")
    return ctrl


def controls():
    def view(z):
        d=np.full((480,640),round(64*18000/z),"u2")
        return None,None,d,np.full_like(d,130,"u1")
    a,b=view(664.),view(620.)
    first=cf.prepare(dict(box=shape(),converged=False),a,cam)
    second=cf.prepare(dict(box=shape(90),converged=True),b,cam)
    ref=dict(previous=first["box"],box=second["box"],converged=True)
    assert not first["standalone"]
    assert cf.admit(first,second,ref,a,b,cam)["individual_converged"]==[False,True]
    rejects(lambda:cf.joint(None,None,cam),"confirm_same_box")
    rejects(lambda:cf.admit(first,second,dict(ref,converged=False),a,b,cam),"did_not_converge")
    rejects(lambda:cf.admit(first,second,dict(ref,box=shape(90,a=167)),a,b,cam),"mismatched_spans")
    rejects(lambda:cf.admit(first,dict(second,box=shape(90,b=120)),ref,a,b,cam),"different_contours")
    rejects(lambda:cf.admit(first,first,dict(ref,box=first["box"]),a,a,cam),"angle_difference")
    rejects(lambda:cf.admit(first,second,ref,a,a,cam),"depth_conflict")
    check=dict(independent=False,compatible=True)
    cost=dict(converged=True,blur=[.9,1.1],loss_delta=0.)
    assert cf.evidence(check,cost)=="common_profile"
    rejects(lambda:cf.evidence(check,dict(cost,loss_delta=120.)),"incompatible_parcels")
    rejects(lambda:cf.evidence(check,dict(cost,converged=False)),"did_not_converge")
    rejects(lambda:cf.evidence(check,dict(cost,loss_delta=float("nan"))),"invalid_covariance")
    rejects(lambda:cf.evidence(dict(check,compatible=False),cost),"incompatible_parcels")
    rejects(lambda:cf.share(((a,),(a,)),cam),"duplicate_exposure")
    print("PASS coupled optimizer convergence, association, spans, contour, angle and ray vetoes")


def wrong_background():
    q=Counter()
    for j,key,(l,r,d,c),cam,b,h in cases(SINGLE_BG,wrong=True):
        try:cf.ref.empty_support.seed((l,r),d,c,cam,b)
        except m.NUMERIC as e:q[str(e)]+=1
        else:q["candidate"]+=1
    print("unrelated reference candidates",q)
    return q


if __name__=="__main__":
    from desk_ledger_v10 import BLANK
    import argparse
    cli=argparse.ArgumentParser()
    cli.add_argument("--all-pairs",action="store_true")
    full=cli.parse_args().all_pairs
    SINGLE_BG=next(iter(BLANK))
    controls()
    prev=seal()
    cases1=exhaustive(SINGLE) if full else crossed()
    cases2=wrong_background()
    require(prev==seal(),"code drift")
    p=WORK/("mismatch_"+stamp()+".json")
    print(p.name,store(p,dict(train_only=True,sources=prev,test=sha(Path(__file__)),
                  rig=SINGLE,all_pairs=full,background=SINGLE_BG,parcel=cases1,reference=cases2),True))
    require(not cases2["candidate"],"background accepted")
    require(not (cases1["accepts"] if full else cases1["false_accept"]),"different parcel accepted")
