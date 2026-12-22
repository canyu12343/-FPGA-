"""Two-face search, gated by independent edge checks in both cameras.

All inputs belong to one exposure. The direct fit stays independent of the
more permissive search for additional upright surfaces.
"""
import numpy as np
import cv2
from udp_contest_v9 import reliable
from . import panels,wall_native as direct,support_vote as votes,carton_now,roof_contract


# Rows at independent positions of each projected segment, not a learned
# template. Black borders cannot vote. Subpixel locations are image pixels.
PROBES=np.linspace(-5.,5.,21,dtype="f")
WEIGHT=np.linspace(.12,.88,27,dtype="f")
EDGES=("far_vertical","crease","foot","top","back","return_vertical")


def segment_votes(image,points,pairs):
    ends=points[pairs]
    line=ends[:,1]-ends[:,0]
    length=np.linalg.norm(line,axis=1)
    n=line[:,::-1]*[1.,-1.]/np.maximum(length[:,None],.001)
    along=ends[:,:1]+WEIGHT[None,:,None]*line[:,None]
    coords=along[:,:,None,:]+PROBES[None,None,:,None]*n[:,None,None,:]
    good=((coords>=1.)&(coords<[638.,478.])).all(axis=(-1,-2))&(length[:,None]>=9.)
    x=coords.astype("f").reshape(-1,len(PROBES),2)
    pixels=cv2.remap(image,x,None,cv2.INTER_LINEAR).reshape(len(pairs),len(WEIGHT),-1).astype("f")
    # Central two-pixel derivative. Use its centre of energy, not the
    # arbitrary first element of a saturated maximum.
    z=pixels[:,:,4:]-pixels[:,:,:-4]
    energy=np.square(z)
    signed=z.sum(2)
    peak=(energy*PROBES[2:-2]).sum(2)/np.maximum(1.,energy.sum(2))
    clean=(good&(abs(peak)<=1.5)&(np.abs(z).max(2)>=8.)&
          (abs(signed)>=.67*np.abs(z).sum(2)))
    return np.stack([((signed<0)&clean).sum(1),((signed>0)&clean).sum(1)],axis=1)


def evidence(value,data):
    box=value["box"]
    s=value["return_face"]
    i=2 if s["direction"]>0 else 0
    pairs=np.array([[2-i,3-i],[i,i+1],[0,2],[1,3],[5,7],[i+4,i+5]])
    a,b=(segment_votes(data[j],np.asarray(box[name]),pairs) for j,name in enumerate(("left","right")))
    return dict(zip(EDGES,np.minimum(a,b).max(axis=1).tolist(),strict=True))


def enough(check):
    try:
        if set(check)!=set(EDGES) or not all(type(n) is int and 0<=n<=27 for n in check.values()):return False
        # Two exterior verticals keep a paper stripe or a short proposal
        # from passing as the entire solid. Both depth and base are necessary.
        return (min(check[x] for x in ("far_vertical","return_vertical","back","foot"))>=14 and
                max(check["crease"],check["top"])>=14)
    except (TypeError,KeyError,ValueError):return False



def above_lid(v,cam,data):
    """Does an upright textured sheet continue above the estimated crease?

    Three pixels are the radius of a 7 x 7 descriptor. Test additional
    rows against both front and top predictions on measured rays, so
    protruding clutter on one end cannot reject the rest of the lid.
    """
    box=v["box"]
    w=v["wall"]
    foot=v["checks"]["foot_offset"]
    gap=(w["top"]-foot-box["dims"][2])/w["scale"]
    result=dict(foot_mm=foot,excess_px=gap,checked=False,known=0,front=0,bands=0)
    if gap<=3.:return result
    points=np.asarray(box["corners"])
    up=points[1]-points[0]
    normal=points[4]-points[0]
    unit=up/np.linalg.norm(up)
    steps=np.linspace(3.,min(gap,12.),7)*w["scale"]
    along=np.linspace(.10,.90,32)[:,None]
    edge=points[1]+along*(points[3]-points[1])
    layer=edge[None,:,:]+steps[:,None,None]*unit
    x,y=np.rint(panels.project(layer,cam)).astype(int).transpose(2,0,1)
    ok=(x>=0)&(x<640)&(y>=0)&(y<480)
    x=x.clip(0,639);y=y.clip(0,479)
    codes,conf=data[2][y,x],data[3][y,x]
    ray=np.stack(((x-cam["cx"])/cam["fx"],(y-cam["cy"])/cam["fy"],np.ones_like(x)),axis=2)
    a=normal@points[0];b=unit@points[1]
    if a<=0. or b>=0.:raise ValueError("invalid viewing angle")
    fb=cam["fx"]*cam["baseline_mm"]
    front=(ray@normal)*fb/a
    lid=(ray@unit)*fb/b
    known=ok&reliable(codes,conf)&(front>lid+.5)
    match=codes/64.-cam["d_cx"]
    good=known&(abs(match-front)<.65)&(abs(match-front)<abs(match-lid))
    n=int(good.sum())
    strips=int((good.reshape(7,4,8).sum(axis=(0,2))>=12).sum())
    return dict(result,checked=True,known=int(known.sum()),front=n,bands=strips)


def no_continuation(value):
    import math
    try:
        w=value["wall"]
        info=value["top_check"]
        z=value["box"]["dims"][2]
        if set(info)!={"foot_mm","excess_px","known","front","bands","checked"}:return False
        foot,gap,n,wins,k=(info[f] for f in ("foot_mm","excess_px","known","front","bands"))
        if (not all(type(a) in (int,float) and math.isfinite(a) for a in (foot,gap)) or
            not all(type(a) is int for a in (n,wins,k)) or
            not 224>=n>=wins>=12*k>=0 or k>4 or not 0<w["scale"] or
            not math.isclose((w["top"]-foot-z)/w["scale"],gap,abs_tol=1.e-7)):return False
        if gap<=3.:return info["checked"] is False and not any((n,wins,k))
        return info["checked"] is True and not (wins>n*.5 and k>=3)
    except (TypeError,KeyError,ValueError,OverflowError,IndexError):return False


def confirm(v,cam,data):
    candidate=dict(v,top_check=above_lid(v,cam,data))
    if no_continuation(candidate):return candidate
    return dict(method="carton",engine="native_roof",reason="front_above_lid")


def direct_record(value):
    return (value.get("proposal")=="upright_front" and value.get("engine")=="native_roof" and
            value.get("roof_mode")=="direct" and direct.valid(value.get("wall")) and
            value["wall"]["mode"]==1 and roof_contract.valid_record(value) and no_continuation(value) and
            not any(k in value for k in ("island","return_face","support_fit","rim_votes")))


def return_record(value):
    return (votes.supported(value) and value["return_face"]["confirmed"]==1 and
            enough(value.get("rim_votes")) and "island" not in value and no_continuation(value))


def decide(first,other,data,cam):
    if first.get("box"):
        return confirm(dict(first,proposal="upright_front"),cam,data)
    if first["reason"] in ("occluded_carton","dim","locator_fault"):return first
    if other["reason"] in ("occluded_carton","near_surface"):return other
    if other.get("box") and other["return_face"]["confirmed"]==1:
        check=evidence(other,data)
        if enough(check):return confirm(dict(other,rim_votes=check),cam,data)
    if not first.get("plane") and not other.get("box") and other.get("plane"):
        return other
    if first["reason"]=="too_little_table" and not other.get("box"):
        return other
    return first


def solve(meta,raw):
    first=direct.camera(meta,raw)
    if first.get("box") or first["reason"] in ("occluded_carton","dim","locator_fault"):
        return decide(first,None,carton_now.decoded(raw) if first.get("box") else None,meta["cam"])
    # Try a broader floor search only when the first surface was rejected.
    mode=5 if first["reason"]=="too_little_table" else 6
    secondary=votes.camera(meta,raw,mode)
    return decide(first,secondary,carton_now.decoded(raw) if secondary.get("box") else None,meta["cam"])
