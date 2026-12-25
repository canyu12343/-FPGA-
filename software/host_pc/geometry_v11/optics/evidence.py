"""Challenge support-independent cuboids without nominal distance or dimensions."""
from dataclasses import dataclass
import time
import numpy as np
from .. import burst, measure
from ..panels import need
from ..joint import bundle, current
from . import adjust, edgels, native, vanishing


def flat_alternative(cam, box, observed):
    """Check an unrestricted single plane as an alternative to a corner.

    Use disjoint interleaved tiles on each visible face to estimate the
    affine single plane, then measure residuals on the opposite fold. The
    two-face seed has already seen these pixels. This is an ambiguity veto,
    not an independent estimate of absolute accuracy or generalization.
    """
    corners = np.asarray(box["corners"])
    sample = bundle.quantized_observations(cam,corners,*observed)
    error = abs(sample.error(corners,cam))
    ids = sample.ray[:,3].astype(int)
    needed = np.flatnonzero(np.asarray(sample.counts)>=6)
    need(len(needed)>=2,"not_two_supported_faces")
    weights = 1./np.sqrt(np.bincount(ids)[ids])
    scores = []
    for start in (0,1):
        test = np.zeros(len(ids),bool)
        for k in needed:
            order = np.flatnonzero(ids==k)
            test[order[start::2]] = True
        x,d = sample.ray[~test,:3],sample.code[~test]
        w = weights[~test]
        for _ in range(6):
            v,_,rank,_ = np.linalg.lstsq(x*w[:,None],d*w,rcond=None)
            need(rank==3,"degenerate_flat_fit")
            w = weights[~test]/np.sqrt(1.+((x@v-d)/.24)**2)
        diff = abs(sample.ray[:,:3]@v-sample.code)-error
        scores.append(float(np.mean([np.median(diff[test & (ids==k)]) for k in needed])))
    return dict(gain_px=float(np.mean(scores)), folds=scores, tiles=sample.counts)


def fuse(proposals):
    usable = [(c,b,m) for c,b,m in proposals if "dims" in b]
    need(usable,"no_upright_model")
    first,seed,_ = usable[0]
    for _,other,_ in usable[1:]:
        shift = np.linalg.norm(np.asarray(seed["xyz"])-other["xyz"])
        ratio = np.log(np.asarray(seed["dims"])/other["dims"])
        need(np.max(abs(ratio))<.075 and shift<.025*seed["rig_range_mm"],"ambiguous_support")
    return first,seed


def challenge(chart, box, evidence, frames):
    """A successful burst must remeasure in both non-overlapping halves."""
    engine = current.Refit(chart,evidence.eyes,*evidence.observed,box)
    hits, values = [], []
    for i,frame in enumerate(frames):
        l,r,q,c = measure.planes(frame)
        try:
            value = engine.update((l,r),q,c)
        except measure.NUMERIC:
            continue
        hits.append(i)
        values.append(value["dims"])
    need(sum(j<4 for j in hits)>=3 and sum(j>=4 for j in hits)>=3,
         "unstable_upright")
    spread = np.ptp(np.log(values),axis=0)
    need(spread.max()<.04,"unstable_upright_extent")
    return engine,dict(frames=len(hits),spread=spread.tolist())


def verify(c,seed,evidence,frames):
    angle_check = flat_alternative(c.cam,seed,evidence.observed)
    need(angle_check["gain_px"]>2./64.,"flat_alternative_before")
    # No measured floor. Recenter the loose level prior on the recovered
    # contact, not on a separate depth estimate from some part of the room.
    h = -np.mean(np.asarray(seed["corners"])[::2]@c.n)
    local = native.Chart((c.n,h),c.cam)
    adjusted,fit = adjust.run(local,evidence.eyes,*evidence.observed,seed,
                              edges=edgels.extract,level=.022)
    need(fit["lines"]>=5 and fit["pixel_shift"]<=4. and
         np.max(abs(np.log(fit["ratio"])))<.075,"weak_upright_initialization")
    need(fit["after"][0]<.70 and fit["after"][1]<.28,"large_upright_residual")
    final = dict(adjusted,method=seed["method"],adjusted=True,reference="verticals")
    final_check = flat_alternative(c.cam,final,evidence.observed)
    need(final_check["gain_px"]>2./64.,"flat_alternative_after")
    engine, votes = challenge(local,final,evidence,frames)
    proof = dict(before=angle_check, after=final_check, optical=fit, repeated=votes)
    return engine, final, proof


@dataclass
class Result:
    engine: object
    model: dict
    primary: dict
    evidence: dict


def inspect(frames, cam):
    """Only input data is a burst and calibrated optics. No history."""
    start = time.perf_counter()
    ev = native.Evidence(frames)
    motion = burst.check([(p["raw_left"].copy(),p["raw_right"].copy()) for p in frames])
    need(motion<=1.,"moved_surface")
    pole,candidates = vanishing.discover(ev,frames,cam)
    info = dict(normal=pole.normal.tolist(),count=pole.count,rms_px=pole.rms_px,
                pitch_sensitivity=pole.pitch_sigma,span=pole.span, starts=len(candidates))
    seed = {}
    try:
        chart,seed = fuse(candidates)
        engine,model,info["proof"] = verify(chart,seed,ev,frames)
    except measure.NUMERIC as exc:
        engine,model = None,dict(reason=str(exc)[:76])
    info["ms"] = (time.perf_counter()-start)*1000.
    return Result(engine,model,seed,info)
