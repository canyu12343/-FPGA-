"""Evaluate the component veto separately from dimensional estimation."""
from dev_pixels import np,ROOT,WORK,INPUT_SHA,INDEX,HD_LOG,sha,get,store,Path,require
from evaluation_reference import read,LEVELS
from contest_score import pct

def iou(u,v):
    if u is None or v is None:return 0.
    a,b=np.array(u),np.array(v)
    area=lambda x,y:np.maximum(0,y-x+1).prod()
    inside=area(np.maximum(a[:2],b[:2]),np.minimum(a[2:],b[2:]))
    return float(inside/(area(a[:2],a[2:])+area(b[:2],b[2:])-inside))

def bench(tag):
    p=WORK/"admission.json"
    source=get(p)
    require(source['inputs']==INPUT_SHA==sha(INDEX) and source["train_only"] and not source["physical"],"not VGA TRAIN")
    for name,checksum in source["source"].items():
        f=Path(__file__).with_name(name) if name=="admission_replay.py" else ROOT/"software/host_pc/geometry_v10"/name
        require(checksum==sha(f),"source changed "+name)
    index=get(INDEX)
    scores=WORK/tag/"score.json"
    reference=[v for v in read() if v["group"]=="vga"]
    detail=get(scores)["details"]["V10"]["vga"]
    groups={}
    samples=[]
    for r,t,b in zip(source["rows"],reference,detail,strict=True):
        i=r["i"]
        require(i==b["i"]==t["i"] and r['key']==t['identity']==index[str(i)]['raw'], "identity")
        blank=not t["has"]
        c=r["strict"]["box"]
        origin=r["scene"]
        row=dict(z=t["z"],has=t["has"],cell=bool(c),scene=bool(origin),ms=r["ms"],
                 zero_dc=index[str(i)]['cal']['d_cx']==0)
        if not blank:
            hit=iou(c,t["bb"])>=.5
            located=bool(origin and iou(origin["box"],t["bb"])>=.5)
            row.update(cell_located=hit,scene_located=located,fit=b["output"],accurate=b["size_ok"],
                       lost_if_required=bool(b["size_ok"] and not c),hit_either=hit or located)
            if located:
                row["surface_mm"]=float(np.linalg.norm(np.array(origin["xyz"])-t["visible"]))
        samples.append(row)
    for name,seq in [("all",samples),("zero_dc",[t for t in samples if t["zero_dc"]])]:
        groups[name]={}
        for z in [None,*LEVELS]:
            pos=[r for r in seq if r['has'] and (z is None or z==r['z'])]
            neg=[r for r in seq if not r['has'] and (z is None or z==r['z'])]
            parts={k:sum(int(r[k]) for r in pos) for k in ("cell","scene","cell_located","scene_located","hit_either","fit",
                                                           "accurate","lost_if_required")}
            parts.update(n=len(pos),neg=len(neg),neg_cell=sum(r['cell'] for r in neg),neg_scene=sum(r['scene'] for r in neg),
                surface_mm=pct([v['surface_mm'] for v in pos if 'surface_mm' in v]),
                host_ms=pct([v['ms'] for v in pos]))
            groups[name][str(z or "all")]=parts
    return dict(train_only=True,physical=False,source=sha(p),predictions=sha(scores),
                scorer=sha(Path(__file__)),groups=groups)

if __name__=="__main__":
    import sys
    tag=sys.argv[1]
    require(tag.isalnum(),"tag")
    result=bench(tag)
    for g,u in result["groups"].items():
        for z,a in u.items():
            print(g,z,*(a[k] for k in ("n","cell","cell_located","scene_located","hit_either","lost_if_required","neg","neg_cell","neg_scene")))
    print(store(WORK/tag/"admission_score.json",result,True))
