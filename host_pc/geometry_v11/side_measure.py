"""Report only the independently measured face when the opposite end is hidden."""
import math
import numpy as np
from udp_contest_v9 import reliable
from . import panels as pn,visibility,surface_hint,carton_now,measure,crease_native as cn
from . import return_gate as rg,corner_native as kernel,wall_native as wn,support_vote as sv

def ends(box,cam,data):
    corners=np.asarray(box["corners"])
    e=np.asarray(box["left"])
    # The two candidate exterior verticals must be the two silhouettes.
    top=e[[1,3,5,7]];low=e[[0,2,4,6]]
    u=(top+low)*.5
    delta=top-low
    n=delta[:,::-1]*[-1.,1.]/np.linalg.norm(delta,axis=1)[:,None]
    foot=low.mean(0)
    n=np.where(((u-foot)*n).sum(1,keepdims=True)>0,n,-n)
    hull=((u[:,None]-u[None])*n[:,None]).sum(2).min(1)>=-.1
    k=np.where(hull)[0]
    if len(k)!=2:return None
    k=k[np.argsort(u[k,0])]
    cv=corners[2*k];dv=corners[2*k+1]-cv
    ps=cv[:,None]+np.linspace(.12,.88,31)[None,:,None]*dv[:,None]
    v=pn.project(ps,cam)
    a,b=np.rint(v[:,:,None,:]+n[k,None,None,:]*np.array([4.,7.,10.,14.])[:,None]).astype(int).transpose(3,0,1,2)
    valid=(a>=0)&(a<640)&(b>=0)&(b<480)
    a=a.clip(0,639);b=b.clip(0,479)
    c=data[2][b,a]
    ok=valid&reliable(c,data[3][b,a])
    z=cam['fx']*cam['baseline_mm']/ps[:,:,2,None]
    off=c/64.-cam["d_cx"]-z
    known=ok.sum(2)>=2
    close=((off>.7)&ok).sum(2)>=2
    far=((off<-.8)&ok).sum(2)>=2
    close&=~far
    return [dict(corner=int(k[i]*2),known=int(known[i].sum()),near=int(close[i].sum()),
            far=int(far[i].sum())) for i in range(2)]


def supported(d):
    try:
        def same(a,b):return math.isclose(a,b,abs_tol=1.e-6)
        if (set(d)!=set(kernel.CLOSURE) or
            not all(type(a) in (int,float) and math.isfinite(a) for a in d.values())):return False
        (stage,coarse,vertical,offset,normal,n,scatter,gap,span,base,foot,h1,h2,merit,
         delta,by_lid,level,lift,scale,spread,coupled,width,height,tiles,actual,rear,
         contact,step,coverage,med,ok)=(d[k] for k in kernel.CLOSURE)
        return (stage==13 and .6<vertical<=1. and abs(offset)<1.5*normal and
            all(a==int(a) for a in (n,tiles,actual,rear)) and 23<=n<=51 and
            0<=scatter<.55 and 0<=gap<.55 and span>10*normal>0 and same(span,coarse+offset) and
            abs(base)<3. and .55<foot<=1. and min(h1,h2,by_lid,level)>0 and .2<=merit<=1. and
            abs(delta)<2.5 and same(h1-h2,step*delta) and abs(lift)<2.5 and
            same(level,.5*(h1+h2)+step*lift) and scale>0 and abs(spread)<1.75 and
            same(span+scale*spread,by_lid) and abs(coupled)<1.75 and
            same(height,level+(coupled-.5*base)*step) and width>16.*step>0 and
            height>0. and 4<=tiles<=2600 and 40<=actual<=640*480 and 2<=rear<=4 and
            .45<coverage<=1. and med>=0 and ok==1.)
    except (KeyError,TypeError,ValueError,OverflowError):return False


def end_ok(r):
    try:
        return (set(r)=={"corner","known","near","far"} and all(type(v) is int for v in r.values()) and
           r["corner"] in (0,2,4,6) and min(r["far"],r["near"])>=0 and
           31>=r["known"]>=r["far"]+r["near"])
    except (TypeError,KeyError):return False


def clear(r):
    return end_ok(r) and r["known"]>=16 and r["near"]<=4 and r["far"]*2>r["known"] and r["far"]>=12


def exterior_ok(bound):
    """An end can project onto the table or the extended front, never an occluder."""
    try:
        return (len(bound)==2 and bound[0]["corner"] in (0,4) and bound[1]["corner"] in (2,6) and
                all(end_ok(a) and a["known"]>=12 and a["near"]<=4 for a in bound))
    except (KeyError,IndexError,TypeError):return False


def consistent(d):
    # Check the two estimates in both projected normals. The angular
    # resolutions can differ strongly for a foreshortened lid or a side.
    # A one-pixel change of a complete model must cover the discrepancy
    # of the two independent measurements. The lower edge moves by half
    # of its raw offset after centering. Do not use a good lid residual
    # to hide contradictory foot or vertical evidence.
    return max(abs(d["span_mm"]-d["by_lid_mm"])/d["normal_mm"],
               abs(d["gap_px"]),abs(d["coupled_px"]),abs(d["spread_px"]),
               abs(d["foot_px"])*.5,abs(d["tile_shift_px"]))<1.


def complete_record(v):
    try:
        d=v["closure"]
        w=v["wall"]
        end=v["ends"]
        return (v["proposal"]=="independent_side" and v["engine"]=="native_roof" and
            w["mode"]==1. and wn.valid(w) and supported(d) and consistent(d) and d["scale"]==w["scale"] and
            sv.side_supported(v["return_face"]) and v["return_face"]["confirmed"]==1 and
            exterior_ok(end) and all(clear(r) for r in end) and
            sorted(r["corner"] for r in end) in ([0,6],[2,4]) and
            rg.no_continuation(v) and v["roof_mode"]=="direct" and
            v["top_check"]["foot_mm"]==d["contact_mm"] and
            np.allclose(v["box"]["dims"],[*sorted([d["span_mm"],d["width"]],reverse=True),d["height"]],
                        atol=1.e-6,rtol=0.) and
            visibility.valid(v["visibility"]) and not visibility.blocked(v["visibility"]))
    except (TypeError,KeyError,ValueError,OverflowError):return False


def face_record(r):
    try:
        if set(r)!={"end","opposite","height","span","side","points","tiles","agree","known",
                     "vertical","coverage","gap","scatter","spread","offset","samples"}:return False
        end,opp=r["end"],r["opposite"]
        if not clear(end) or not end_ok(opp) or clear(opp) or end["corner"]+opp["corner"]!=6:return False
        if (not sv.side_supported(r["side"]) or r["side"]["confirmed"]!=1 or
                (end["corner"]==6)!=(r["side"]["direction"]>0)):return False
        if not all(type(r[k]) in (int,float) and math.isfinite(r[k]) for k in r
                   if k not in ("end","opposite","side")):return False
        if not all(type(r[k]) is int for k in ("points","tiles","agree","known","samples")):return False
        return (0<min(r["height"],r["span"]) and 40<=r["points"]<=640*480 and 5<=r["tiles"]<=9 and
          96<=r["known"]<=357 and max(64,.48*r["known"])<=r["agree"]<=r["known"] and
          .6<r["vertical"]<=1. and .55<r["coverage"]<=1. and 0<=r["gap"]<.55 and
          0<=r["scatter"]<.55 and abs(r["spread"])<2.5 and abs(r["offset"])<3. and
          23<=r["samples"]<=51)
    except (TypeError,KeyError,ValueError,OverflowError):return False


def one_face(box,cam,data,depth,edge,end,opposite):
    # Use the visible short/long side only. Do not decide which label is
    # correct without observing the other span. Do not publish its length,
    # even as part of an auxiliary certificate.
    j=2 if depth["direction"]>0 else 0
    pts=np.asarray(box["corners"])[[j,j+4,j+5,j+1]]
    try:obs=carton_now.front(pts,data,cam)
    except measure.NUMERIC:return None
    view=surface_hint.guide(pts,cam,data)
    if view is None or not surface_hint.checked(view) or view["near"]:return None
    witness=dict(end=end,opposite=opposite,height=edge["height"],span=edge["span_mm"],side=depth,
        points=obs["face_support"],tiles=view["cells"],agree=view["agrees"],known=view["known"],
        vertical=edge["vertical"],coverage=edge["foot_coverage"],gap=edge["eye_delta"],
        scatter=edge["scatter"],spread=edge["spread_px"],offset=edge["foot_px"],samples=int(edge["samples"]))
    if not face_record(witness):return None
    return dict(method="carton",engine="native_roof",reason="visible_side",
                proposal="measured_side",side_witness=witness,**obs)


def observe(cam,raw,x):
    v=dict(cn.describe(cam,0,x[:112]),engine="native_roof",proposal="independent_side",
           roof_mode="direct",profile_reason="vertical_crossing")
    data=carton_now.decoded(raw)
    bound=ends(v["box"],cam,data)
    if bound is None:return None
    arm=dict(zip(sv.SIDE,x[138:147].tolist()+[1.,0.],strict=True))
    close=dict(zip(kernel.CLOSURE,x[148:].tolist(),strict=True))
    if not (sv.side_supported(arm) and supported(close)):raise ValueError("invalid independent measurements")
    j=1 if arm["direction"]>0 else 0
    v.update(wall=dict(zip(wn.FIELDS,x[112:130].tolist(),strict=True)),ends=bound,
             closure=close,return_face=arm)
    test=visibility.check(v,cam,data)
    if clear(bound[j]) and not clear(bound[j^1]):
        single=one_face(v["box"],cam,data,arm,close,bound[j],bound[j^1])
        if single:return single
    if not test.get("box"):return test
    if not all(map(clear,bound)) or not consistent(close):return None
    v=rg.confirm(test,cam,data)
    if v.get("box") and not complete_record(v):raise ValueError("missing independent evidence")
    return v


def camera(meta,raw,broad=False):
    if meta["dim"] or not meta["loc_ok"] or meta["loc_error"]:
        return dict(method="carton",engine="native_roof",reason="dim" if meta["dim"] else "locator_fault")
    status,x=kernel.integrated(raw,meta["cam"],broad)
    if not status:
        a=observe(meta["cam"],raw,x)
        if a:return a
    return dict(method="carton",engine="native_roof",reason=cn.base.ERRORS[status] if status else "uncertain_ends")


def protect(v,cam,raw):
    if not v.get("box"):return v
    outside=ends(v["box"],cam,carton_now.decoded(raw))
    if exterior_ok(outside):return dict(v,exterior=outside)
    return dict(method="carton",engine="native_roof",reason="blocked_end")


def solve(meta,raw):
    a=wn.camera(meta,raw)
    if a["reason"] in ("dim","locator_fault"):return a
    cam=meta["cam"]
    if a.get("box"):
        a=protect(rg.decide(a,None,carton_now.decoded(raw),cam),cam,raw)
        if a["reason"]!="blocked_end":return a
    wide=a["reason"]=="too_little_table"
    side=camera(meta,raw,wide)
    if side.get("side_witness"):return side
    if a["reason"] in ("occluded_carton","blocked_end"):return a
    if side.get("box") or side["reason"] in ("occluded_carton","front_above_lid"):return side
    if side["reason"]=="too_little_table" and wide:return side
    b=sv.camera(meta,raw,5 if wide else 6)
    return protect(rg.decide(a,b,carton_now.decoded(raw) if b.get("box") else None,cam),cam,raw)
