"""Independent reader of committed, TRAIN-only VGA cuboid diagnostics."""
from train_io import OUT,Path,require,sha,store,get,np,cv2,sys
from train_proposals import PACK,DESIGN
from placement_matrix import box
from score import dimensions
import re,collections
def hull(poly):return cv2.convexHull(np.array(poly,'f'))
def overlap(u,v):
    a,b=map(hull,(u,v))
    z=cv2.intersectConvexConvex(a,b)[0]
    return float(z/max(1.,cv2.contourArea(a)+cv2.contourArea(b)-z))
def project(meta):
    E,C,half,_=box(meta)
    xyz=(np.indices((2,2,2)).reshape(3,-1).T*2.-1.)*half@E+C
    cam=meta["cam"]
    p=xyz[:,:2]/xyz[:,2:]*[cam['fx'],cam['fy']]+[cam['cx'],cam['cy']]
    return xyz,C,p
def item(r,m):
    xyz,center,target=project(m)
    B=m['cam']['baseline_mm']
    row=dict(j=r["j"],material=r["key"].split("_")[0],z=m["z"],pitch=m['pitch'],ms=r["ms"],reason=r['reason'])
    if r.get("table"):
        dot=-np.array(r["table"]["down"])@box(m)[0][2]
        row['angle']=float(np.rad2deg(np.arccos(np.clip(dot,-1.,1.))))
    if "box" in r:
        x,y,X,Y=r["box"]
        row["roi"]=overlap([[x,y],[x,Y],[X,Y],[X,y]],target)
    if "pose" not in r:return row
    def metric(v):return dimensions(np.array(v)*B,m,m['z'])
    row.update(iou=overlap(r["poly"],target),center_mm=float(np.linalg.norm(np.array(r["range"])*B-center)),
               raw=metric(r["seed"][3:]),size=metric(r["span"]),edges=r['edges'],
               coverage=r['coverage'],cost=r['cost'],res=r['depth_err'],planes=r['planes'])
    return row

def pct(a):
    return np.percentile(a,[50,90,100],axis=0).round(3).tolist() if a else []
def describe(rows):
    pivots=[r for r in rows if 'size' in r]
    s=dict(n=len(rows),angles=pct([r['angle'] for r in rows if 'angle' in r]),fits=len(pivots),
           status=dict(collections.Counter(r["reason"] for r in rows)),
           center_mm=pct([r['center_mm'] for r in pivots]),
           iou50=sum(r["iou"]>=.5 for r in pivots),iou85=sum(r["iou"]>=.85 for r in pivots),
           raw=pct([r["raw"]['max_pct'] for r in pivots]),refined=pct([r["size"]['max_pct'] for r in pivots]),
           per=pct([np.abs(r["size"]["err_pct"]) for r in pivots]),
           strict=sum(r["size"]['good'] for r in pivots),
           below5=sum(r["size"]['max_pct']<5 for r in pivots),
           below10=sum(r["size"]['max_pct']<10 for r in pivots),ms=pct([r["ms"] for r in rows]))
    return s
def evaluate(tag,sig):
    require(re.fullmatch(r"boxtable_\d{8}_\d{6}_\d{6}",tag),"run")
    source=OUT/(tag+'.json')
    require(sha(source)==sig and sha(PACK/"design.json")==DESIGN,"prediction or design seal")
    archive=get(source)
    require(archive["train"] and archive["synthetic"] and not archive["physical"] and len(archive['rows'])==80,
            "training designation")
    truth=get(PACK/"design.json")["training"]
    rows=[]
    for r in archive["rows"]:
        require(r["j"]==len(rows) and re.fullmatch(r"(carton|white)_\d{3}\.npz",r["key"]),"order")
        m=truth[int(r["key"][-7:-4])]
        require(m["size"]==[640,480],"resolution")
        rows.append(item(r,m))
    groups=dict(all=describe(rows))
    for z in (500,1000):
        for typ in ("carton","white"):
            key=typ+str(z)
            groups[key]=describe([r for r in rows if r["z"]==z and r['material']==typ])
    suite=dict(source=tag,hash=sig,scorer=sha(Path(__file__)),groups=groups,rows=rows,train=True,physical=False)
    print("SCORE",tag,store(OUT/(tag+"_score.json"),suite,True))
    print("group N fit IoU50 IoU85 strict <5% <10% max LH WV% p50/p90/max centroid/mm p50/p90/max")
    for name,d in groups.items():
        print(name,*(d[k] for k in ("n","fits","iou50","iou85","strict","below5","below10","refined","center_mm")))
    print("angular error",groups['all']['angles'],"ms",groups['all']['ms'])
if __name__=="__main__":evaluate(*sys.argv[1:])
