"""Score after inference. The interval targets here are engineering goals only.

The replayed input tiers are NOT a probability sample. Report coverage, hard
misses, adverse outputs, and errors on the reported subset separately.
"""
from dev_pixels import (np,get,sha,require,WORK,SIM,ROOT,OUT,RESULTS,HD_INDEX,HD_LOG,INPUT_SHA,store,
                        dump,Path,stamp,hashlib,stamp_sources)
from evaluation_reference import LEVELS,read,REF
from frozen_methods import tables,additional,ANCHOR,FIXED,MULTI
from collections import Counter

def baselines(tag):
    versions=stamp_sources()
    files={}
    data={}
    for method,n in (("joint_H",1),("v7",3)):
        rows=[]
        for part in range(n):
            f=WORK/tag/f"{method}_{part}_{n}.json"
            a=get(f)
            require(a['train_only'] and not a["physical"] and a["method"]==method and a["part"]==part and
                    a["count"]==n and a['tag']==tag and a['vga']==INPUT_SHA and a['report']==HD_LOG
                    and a["rtl"]==HD_INDEX and a["versions"]==versions,"input version changed")
            files[f.name]=sha(f)
            rows.extend(a['rows'])
        require(len(rows)==654 and len({(r["group"],r["i"]) for r in rows})==654,"missing replay")
        data[method]=rows
    return files,data

def canonical(x):
    a=np.array(x,float)
    require(a.shape==(3,) and np.isfinite(a).all() and min(a)>0,"nonphysical span")
    return np.array([max(a[:2]),min(a[:2]),a[2]])

def metric(a,t):
    require(t["identity"]==a["source"] and a["group"]==t["group"] and a["i"]==t["i"],"mixed frames")
    exists="dims" in a
    result=dict(i=t['i'],group=t['group'],z=t['z'],has=t['has'],output=exists,
                reason=a.get('reason','estimate' if exists else 'reject'))
    if "ms" in a:result["ms"]=a["ms"]
    if "pair" in a:result["pair"]=a["pair"]
    if not t["has"]:return result
    level=LEVELS[t["z"]]
    result.update(height_px=t["approx_h_px"],family=t["label"][0],size_ok=False,vol_ok=False)
    if not exists:return result
    actual=canonical(a["dims"])
    ratios=actual/canonical(t["dims"])
    errors=(np.r_[ratios,np.prod(ratios)]-1)*100.
    maximum=float(max(abs(errors[:3])))
    result.update(errors=errors.tolist(),worst=maximum,size_ok=maximum<level,
                  vol_ok=bool(maximum<level and abs(errors[3])<level))
    if "center" in a:
        # Centers are in the rectified left camera frame. Match the tape
        # measurement from the rig midpoint to the cuboid center.
        xyz=np.asarray(a["center"],float)
        ref=np.asarray(t["center"],float)
        require(xyz.shape==(3,) and xyz[2]>0 and np.isfinite(xyz).all(),"invalid center")
        observed_B=a["camera"]["baseline_mm"]
        d=np.linalg.norm(xyz-[.5*observed_B,0.,0.])
        d0=np.linalg.norm(ref-[.5*t["true_B"],0.,0.])
        zerr=abs(xyz[2]-ref[2])
        err=abs(d-d0)
        result.update(center_mm=float(np.linalg.norm(xyz-ref)),z_mm=float(zerr),d_mm=float(err),
                      z_pct=float(100*zerr/ref[2]),d_pct=float(100*err/d0),
                      size_z=bool(maximum<level and 100*zerr/ref[2]<level),
                      size_d=bool(maximum<level and 100*err/d0<level))
    return result

def pct(x):
    return np.percentile(np.asarray(x,float),[50,90,95,100],axis=0).round(5).tolist() if len(x) else None

def stats(rows):
    pos=[x for x in rows if x["has"]]
    neg=[x for x in rows if not x["has"]]
    est=[x for x in pos if x["output"]]
    center=[x for x in est if 'd_mm' in x]
    failed=sum(not a["size_ok"] for a in pos)
    goal=lambda a:LEVELS[a["z"]]
    out=dict(positive=len(pos),negative=len(neg),negative_outputs=sum(a['output'] for a in neg),
        fits=len(est),rejected=len(pos)-len(est),LWH=len(pos)-failed,LWHV=sum(a["vol_ok"] for a in pos),
        max_dimension_pct=pct([a['worst'] for a in est]),abs_axes_pct=pct([np.abs(a["errors"]) for a in est]),
        over10=sum(a["worst"]>10. for a in est),
        axis_failures=[sum(abs(a['errors'][i])>=goal(a) for a in est) for i in range(4)],
        only_volume=sum(a["size_ok"] and not a["vol_ok"] for a in est),
        estimates_with_center=len(center),XYZ_mm=pct([x["center_mm"] for x in center]),
        axial_mm=pct([x["z_mm"] for x in center]),range_mm=pct([x["d_mm"] for x in center]),
        range_pct=pct([x["d_pct"] for x in center]),
        LWH_D=sum(x["size_d"] for x in center) if center else None,
        LWH_Z=sum(x["size_z"] for x in center) if center else None,
        cost_ms=pct([x['ms'] for x in pos if 'ms' in x]),
        reject_reasons=dict(Counter(x['reason'] for x in pos if not x["output"])))
    if any('pair' in a for a in pos):
        groups={a["pair"]:[x for x in pos if x["pair"]==a["pair"]] for a in pos}
        require(all(len(v)==2 for v in groups.values()),"pair split")
        out.update(pairs=len(groups),pair_LWH=sum(all(x["size_ok"] for x in item) for item in groups.values()),
                   pair_LWH_D=sum(all(x.get("size_d") for x in item) for item in groups.values()))
    return out

def summarize(rows):
    result={"all":stats(rows)}
    for z in LEVELS:
        group=[r for r in rows if r["z"]==z]
        if group:result[str(z)]=stats(group)
    # Split only by physical observability, never by prediction success.
    for low,high in [(0,5),(5,10),(10,20),(20,1.e6)]:
        group=[r for r in rows if r["has"] and low<=r["height_px"]<high]
        if group and all("pair" not in r for r in group):result["h"+str(low)]=stats(group)
    for family in sorted(set(x['family'] for x in rows if x["has"])):
        group=[r for r in rows if r.get('family')==family]
        if len(group)<len(rows) and family!='rtl':result[family]=stats(group)
    return result

def scores(sets):
    refs={(v['group'],v['i']):v for v in read()}
    details={};summary={}
    for method,values in sets.items():
        require(len({(a['group'],a['i']) for a in values})==len(values),"double counted observation")
        s={};raw={}
        for group in ("vga","rtl"):
            rows=[metric(a,refs[group,a["i"]]) for a in values if a["group"]==group]
            if not rows:continue
            raw[group]=rows
            s[group]=summarize(rows)
        details[method]=raw
        summary[method]=s
    return summary,details

def report(tag):
    sources,groups=baselines(tag)
    groups.update(tables())
    groups.update(additional())
    summary,details=scores(groups)
    require(summary['V10']['vga']['all']['LWHV']==224 and summary['V10']['rtl']['all']['LWHV']==54
        and summary['empty']['rtl']['all']['LWHV']==68 and summary['pair']['rtl']['all']['LWHV']==74,
        "lost prior comparison")
    for m,data in summary.items():
        for g,stats0 in data.items():
            v=stats0["all"]
            print(m,g,*(v[k] for k in ("positive","fits","LWH","LWH_D","LWHV","over10","negative_outputs")),
                  "p90", (v["max_dimension_pct"] or [None,None])[1],"by range", [stats0[str(z)]['LWH'] for z in LEVELS if str(z) in stats0])
    deps=[Path(__file__),Path(__file__).with_name("frozen_methods.py"),REF]
    sources.update({p.name:sha(p) for p in deps})
    sources.update({str(p.relative_to(ROOT).as_posix()):h for p,h in ANCHOR.items()})
    sources.update({k:v[1] for k,v in {**FIXED,**MULTI}.items()})
    print("scores",store(WORK/tag/"score.json",dict(sources=sources,train_only=True,physical=False,
           details=details,summary=summary),True))
if __name__=="__main__":
    import sys
    require(len(sys.argv)==2 and sys.argv[1].isalnum(),"named run")
    report(sys.argv[1])
