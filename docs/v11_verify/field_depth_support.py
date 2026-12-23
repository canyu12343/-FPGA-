"""From one Q6 return to evidence in both halves of an eight-exposure burst.

No cameras, calibration changes, reuse in metrology or blind observations.
A stable return is a repeatability observation, not a ground truth label.
"""
from pathlib import Path
import zlib
import review_history as ledger
from studio_archive import groups, bursts, session, SESSION, EARLY
from field_predict import data_hash
from dev_pixels import cv2, np, stamp, store, require, sha
from geometry_v11 import field_corner
from udp_contest_v9 import reliable
from panel_wire_scan import reduce_pixels

OUTPUT=Path(__file__).resolve().parents[2]/".sim_out/v11"
SHAPE=(480,640)


def window(frames):
    require(len(frames)==8 and all(t.shape==SHAPE for t in frames),"eight VGA frames")
    q=np.stack([t["disp_q"] for t in frames])
    c=np.stack([t["conf"] for t in frames])
    base=reliable(q,c)
    eligible=base & ((c&64)!=0)
    strict=eligible & ((c&128)!=0)
    order,stable=field_corner.observed(frames)
    hits=strict & (np.abs(q.astype(np.int32)-order.astype(np.int32))<=24)
    require(np.array_equal(stable,(hits.sum(0)>=3)&hits[:4].any(0)&hits[4:].any(0))
            and not (stable & ~(strict & (q==order)).any(0)).any(),"non-native return")
    n=eligible.sum(0,dtype=np.uint8)
    last=eligible[-1]
    present=n>0
    screen=(reduce_pixels(frames[-1])>>4)>0
    raster=np.repeat(np.repeat(screen,2,0),2,1)
    both=last & eligible[0]
    diff=np.abs(q[-1].astype(np.int32)-q[0].astype(np.int32))/64.
    # 0 absent, 1 earlier only, 2 present at end, 3 supported without last, 4 both.
    state=np.where(stable,3+last,np.where(last,2,present)).astype(np.uint8)
    require(np.array_equal(state==0,~present) and np.array_equal(state>=3,stable)
            and np.array_equal((state==2)|(state==4),last),"mask identity")
    masks=dict(native=base[-1],last=last,any=present,never=~present,earlier=present&~last,
               stable=stable,recovered=stable&~last,removed=last&~stable,every=n==8,
               screen=raster,painted_without_return=raster&~last,
               last_not_painted=~raster&last,both=both,strict_any=strict.any(0))
    return masks,diff,state


def area(mask,values,diff):
    n=int(mask.sum())
    require(n>0,"zero area")
    counts={k:int(np.count_nonzero(m&mask)) for k,m in values.items()}
    require(counts["screen"]-counts["painted_without_return"]==
            counts["last"]-counts["last_not_painted"] and
            counts["last"]+counts["never"]+counts["earlier"]==n and
            counts["last"]+counts["recovered"]-counts["removed"]==counts["stable"],
            "pixel identities")
    return dict(pixels=n,counts=counts,percent={k:round(100.*v/n,6) for k,v in counts.items()},
                paired_px=np.percentile(diff[mask&values["both"]],[50,90]).tolist() if counts["both"] else None)


def measure(frames,proposal):
    values,diff,state=window(frames)
    out=dict(full=area(np.ones(SHAPE,bool),values,diff))
    if "corners" in proposal:
        # This is an evaluation region based on a model, never a truth mask.
        p=np.rint(proposal["left"]).astype(np.int32)
        mask=np.zeros(SHAPE,np.uint8)
        cv2.fillConvexPoly(mask,cv2.convexHull(p),1)
        inside=cv2.erode(mask,np.ones((7,7),np.uint8)).astype(bool)
        out.update(interior=area(inside,values,diff),
                   edge=area(mask.astype(bool)&~inside,values,diff))
    return out,state


def summarize(rows,key):
    subset=[r[key] for r in rows if key in r]
    require(subset,"empty summary")
    medians={k:float(np.median([s["percent"][k] for s in subset])) for k in subset[0]["percent"]}
    percentiles=[s["paired_px"] for s in subset if s["paired_px"]]
    return dict(groups=len(subset),median_percent=medians,
                paired_groups=len(percentiles),paired_px=np.median(percentiles,axis=0).tolist() if percentiles else None)


def observations(collect=None):
    _,saved=ledger.records()
    order=sorted(saved,key=lambda k:({"measured":0,"earlier":1,"empty":2}[
            saved[k][1]["partition"] if saved[k][1] else "empty"],
            (saved[k][1] or {}).get("tier_mm",0),k))
    rows={}
    home=session(SESSION)
    for batch in (groups(EARLY),bursts(home,'empty_ref'),bursts(home,'dev_tune')):
        for key,frames,_ in batch:
            ident=key[:7]
            require(ident in saved and ident not in rows,"unknown group")
            record,scored=saved[ident]
            require(record["sensor_sha256"]==data_hash(frames),"changed development observation")
            result,state=measure(frames,record["review"])
            result.update(index=order.index(ident)+1,partition=scored["partition"] if scored else "empty",
                          tier_mm=scored["tier_mm"] if scored else 0)
            if collect:collect(ident,state,zlib.crc32(frames[-1].tobytes()),result)
            rows[ident]=result
    require(set(saved)==set(rows) and len(rows)==27 and
            sum("interior" in s for s in rows.values())==19,"archive incomplete")
    return [rows[k] for k in order]


def run():
    cv2.setNumThreads(1)
    rows=observations()
    roll={k:summarize(rows,k) for k in ("full","interior","edge")}
    for dist in (500,1000,2000,3000):
        roll[str(dist)]=summarize([r for r in rows if r["tier_mm"]==dist],"interior")
    for k,r in roll.items():
        print(k,r["groups"],{a:round(b,2) for a,b in r["median_percent"].items()},
              "first_last_px",r["paired_px"])
    receipt=dict(physical_development=True,blind=False,measurement_changed=False,
                 data=ledger.DIGEST,script=sha(Path(__file__)),groups=rows,roll=roll)
    dest=OUTPUT/("depth_coverage_"+stamp()+".json")
    require(dest.resolve()==dest and not dest.exists(),"destination")
    store(dest,receipt)
    print("PASS",dest.name,sha(dest))


if __name__=="__main__":
    run()
