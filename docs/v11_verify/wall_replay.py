"""Cross-check native wall voters on the exact frames used in the earlier sealed comparison."""
import island_replay as parent
from island_replay import (Path,sha,get,store,acquire,require,policy,versions,intake,
                  restore,m,base,optics,cv2,time,argparse,SIZE,island,visibility)
from geometry_v11 import wall_native as votes,wall_route as router
from entry_predict import plan


def pins():
    files=[Path(__file__),Path(router.__file__),Path(votes.__file__),votes.SOURCES[0],votes.MODULE]
    return dict(previous=parent.pins(),added={k.name:sha(k) for k in files})


def verify(v):
    if not v.get("box"):return
    require(policy.checked(v) and not v["box"]["accuracy_verified"] and
            v["face_support"]>=40 and v["lid"]["rear_cells"]>=2 and
            optics.roof_contract.valid_record(v) and visibility.valid(v["visibility"]) and
            not visibility.blocked(v["visibility"]),"missing measurement evidence")
    if v.get("proposal")=="upright_votes":require(votes.valid(v["wall"]),"missing upright evidence")
    if v.get("proposal")=="q6_island":require(island.valid_record(v),"missing contour evidence")


def path(root,label):
    require(label.isalnum(),"experiment name")
    return root/("vote_frame_"+label+".json")


def fixed(series,input_tag,previous,proof,root):
    digest=previous["previous"]
    jobs=[]
    for k in range(SIZE[series]):
        p=parent.output(root,input_tag,k)
        original=get(p)
        streams=intake(root,proof,k,series)
        require(original["pins"]==digest and original["development"] and not original["physical"]
              and original["streams"]==versions(streams),"unsealed comparison")
        for (g,i),v in zip((case for _,cases in plan(series,k) for case in cases),original["rows"],strict=True):
            require((g,i)==(v["group"],v["index"]),"wrong order")
            yield (g,i,v,streams[g][0][i])
        jobs.append(sha(p))
    yield jobs


def predict(series,label,input_tag):
    cv2.setNumThreads(1)
    require(optics.attach() and votes.attach() and island.attach(),"compile native modules")
    root,geom,proof=acquire(series)
    dest=path(root,label)
    require(not dest.exists(),"use a new label")
    frozen=pins()
    *jobs,digests=fixed(series,input_tag,frozen,proof,root)
    rows=[]
    for j,(g,i,prior,ref) in enumerate(jobs):
        f=restore(root/("group_%02d"%g),ref,geom)
        geom.identity(f)
        require(m.identity(f)==prior["frame"],"crossed exposure")
        c=f["certificate"]
        meta=dict(cam=m.camera(geom),dim=m.describe(f)["dim"],loc_ok=c["loc_ok"],loc_error=c["loc_error"])
        cases=("direct","joint","first")
        results={}
        for name in cases[j%3:]+cases[:j%3]:
            t=time.perf_counter()
            if name=="first":v=island.camera(meta,f["raw"])
            else:v=votes.camera(meta,f["raw"],int(name=="joint"))
            results[name]=dict(v,ms=1000*(time.perf_counter()-t))
            verify(v)
        first=results["first"]
        for name in ("direct","joint"):
            v=results[name]
            selected=first
            if router.open_search(first):
                selected=dict(router.choose(first,v),ms=first["ms"]+v["ms"])
            verify(selected)
            results["after_"+name]=selected
        rows.append(dict(group=g,index=i,frame=m.identity(f),results=results))
    require(pins()==frozen,"changed code")
    print("SEALED",series,len(rows),store(dest,dict(physical=False,development=True,
        previous=digests,pins=frozen,rows=rows),True),flush=True)


def gather(series,label,input_tag):
    root,geom,proof=acquire(series)
    frozen=pins()
    before=path(root,label)
    sealed=get(before)
    *jobs,digests=fixed(series,input_tag,frozen,proof,root)
    require(sealed["development"] and not sealed["physical"] and frozen==sealed["pins"] and
            sealed["previous"]==digests,"changed inputs or solver")
    pairs=[]
    for (g,i,old,ref),a in zip(jobs,sealed["rows"],strict=True):
        require((g,i,old["frame"])==(a["group"],a["index"],a["frame"]),"different exposure")
        for v in a["results"].values():verify(v)
        pairs.append((g,i,a["frame"],dict(prior=old["result"],**a["results"]),ref))
    return root,proof,sha(before),pairs


def score(series,label,input_tag):
    root,proof,digest,pairs=gather(series,label,input_tag)
    from parcel_score import projected_target,inspect,check_id,table
    rows=[]
    for g,i,f,methods,reference in pairs:
        check_id(f,reference)
        obj=projected_target(series,g,i,proof["camera"])
        item=dict(group=g,index=i,z=obj[1] if obj else 0,positive=bool(obj))
        for key,v in methods.items():
            out=inspect(v,*obj) if obj else dict(returned=bool(v.get("box")),reason=v["reason"],ms=v["ms"])
            item[key]=dict(out,source=v.get("proposal"))
        rows.append(item)
    report=table(rows,series)
    print("SCORED",store(root/("vote_frame_score_"+label+".json"),dict(inputs=digest,physical=False,
             development=True,report=report,rows=rows,code=sha(Path(__file__))),True))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("action",choices=("predict","score"))
    cli.add_argument("series",choices=(*SIZE,"all"))
    cli.add_argument("label")
    cli.add_argument("--input-tag",default="C")
    a=cli.parse_args()
    for series in (SIZE if a.series=="all" else (a.series,)):
        (predict if a.action=="predict" else score)(series,a.label,a.input_tag)
