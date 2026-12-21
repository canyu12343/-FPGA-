"""Score frozen, unmodified optical wire runs after decoding is complete.

Only synthetic cases in metric_wire_fixture_v10. No camera listener, no
image files, no parameter search. The volume and IoU tests are separate.
"""
from metric_wire_run_v10 import (Path,OUT,load,fixture,verify_program,signature,
   fixed,need,optical,mg,mi,wire,region_oracle,np,cp,re,sys,datetime,strip_hw,cell_hw)
from itertools import product
import json

def rectangle(name,camera):
    C,S,R,_,_,empty=fixture.parameters(None,name)
    if empty:return None
    xyz=(np.array(list(product((-.5,.5),repeat=3)))*S)@R.T+C
    xy=xyz[:,:2]/xyz[:,2:]*[camera['fx'],camera['fy']]+[camera['cx'],camera['cy']]
    # Continuous-area boxes, clipped to the left rectified field of view.
    return np.clip(np.r_[xy.min(0),xy.max(0)],0,[640,480,640,480])

def iou(box,truth):
    if box is None or truth is None:return None
    b=np.array([box['x0'],box['y0'],1+box['x1'],1+box['y1']])
    area=lambda x:np.prod(x[2:]-x[:2])
    inter=np.prod(np.maximum(np.minimum(b[2:],truth[2:])-np.maximum(b[:2],truth[:2]),0))
    return float(inter/(area(b)+area(truth)-inter))

def collect(ids,strip):
    found={};summary={}
    for run in ids:
        need(re.fullmatch(r"opticwire_[0-9]{8}_[0-9]{6}_[0-9]{6}",run),"run name")
        d=OUT/run
        meta=load(d/"input.json")
        root,exe,ctrl=verify_program(meta["engine"])
        grid,prop,_=optical(ctrl)
        need(d.resolve()==d and not meta["image_files"] and meta["test_only"] and meta["synthetic"]
             and not meta.get("profile") and ctrl["source_profile"] is None
             and meta["grid"]==signature(grid) and meta["exe"]==fixed(exe) and
             (ctrl.get("strip",False) or ctrl.get("cell",False))==strip and prop["epoch"]==meta.get("epoch",90),"input receipt")
        candidates=[Path(k.__file__) for k in (fixture,mg,mi,wire,region_oracle,mg.box,mg.box.table)]
        if strip:candidates.extend([Path(mg.desk_strip_v10.__file__),Path(strip_hw.__file__)])
        if ctrl.get("cell",False):candidates.extend([Path(mg.workcell_v10.__file__),Path(cell_hw.__file__)])
        candidates.append(Path(__file__).with_name("metric_wire_run_v10.py"))
        versions={p.name:fixed(p) for p in candidates}
        for name in ("metric_scene_v10.py","metric_wire_run_v10.py"):
            old=root/"frozen"/name
            if "cell" not in ctrl and versions[name]!=meta["sources"][name]:
                versions[name]=fixed(old)
        need(versions==meta["sources"],"source drift")
        proof={"input.json":fixed(d/"input.json")}
        for label in meta["labels"]:
            need(label in fixture.CASES and label not in found,"invalid or duplicate case")
            item=load(d/(label+".json"))
            score=load(d/(label+"_score.json"))
            proof.update({p.name:fixed(p) for p in [d/(label+".json"),d/(label+"_score.json")]})
            need(fixture.score(label,item["solve"])==score,"score drift")
            t=item["trace"];o=item["oracle"];b=item["certificate"];q=item["check"]
            need(t["fired"]==t["seen"]==640*480 and t["opened"]==1 and t["packets"]==1600 and
                 t["bytes"]==2390400 and t["used"]<=32 and t["peak"]<=32768 and
                 t["hash"]==o["crc"] and t["regions"]==o["components"] and
                 b["loc_ok"] and not b["loc_error"] and b["commit_ticks"]==t["commit"] and
                 b["found"]==(q["proposal"] is not None) and q["global_alert"]==b["global_alert"] and
                 b["sectors"]==q["sectors"] and 0<b["alert_ms"]<=50. and
                 (1,2,4,6)[q["global_alert"]]==t["led"],"CCL, transport or alarm")
            truth=rectangle(label,prop["camera"])
            found[label]=(item,score,iou(q["proposal"],truth))
        summary[run]=proof
    need(set(found)==set(fixture.CASES),"need all five synthetic cases")
    return found,summary
def main(before,after):
    ref,rhash=collect(before,False)
    new,nhash=collect(after,True)
    table={}
    for key in fixture.CASES:
        a,sa,u=ref[key];b,sb,v=new[key]
        ac,bc=a["certificate"],b["certificate"]
        # A valid rejection may occur earlier in the chain, e.g. no
        # hardware component instead of no complete optical fit.
        same=sa==sb or (sa["task"]==sb["task"]=="reject" and sa["pass_case"] and
                         sb["pass_case"] and not sa["accepted"] and not sb["accepted"])
        need(a["source_digest"]==b["source_digest"] and same and
             a["check"]["crc32"]==b["check"]["crc32"] and
             a["solve"]["box"]==b["solve"]["box"] and a["pixel"]==b["pixel"] and
             all(ac[k]==bc[k] for k in ("global_alert","sectors","max_q","max_x","max_y",
                 "invalid","excluded","alert_ticks","commit_ticks")),"changed stereo, geometry or safety")
        ok=sb["pass_case"] and ((v is not None and v>=.70) if sb["task"]=="estimate"
                                else not bc["found"])
        table[key]=dict(pass_case=ok,baseline_area=a['oracle']['largest'],strip_area=b['oracle']['largest'],
              before_iou=u,after_iou=v,found=bc["found"],trusted_rows=b['oracle']['support_rows'],
              region=b["check"]["proposal"],alert_ms=bc["alert_ms"],location_ms=bc["location_ms"],
              commit_ms=bc["commit_ms"],extra_ticks=bc["loc_ticks"]-ac["loc_ticks"],
              frame_crc32=a["check"]["crc32"],score=sb)
        print(key,"area",a['oracle']['largest'],b['oracle']['largest'],"iou",u,v,"OK" if ok else "REVIEW")
    folder=OUT/("stripaudit_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    folder.mkdir(exist_ok=False)
    overall=all(item["pass_case"] for item in table.values())
    cp.save(folder/"score.json",dict(cases=table,inputs={**rhash,**nhash},test_only=True,real=False,
         scorer=fixed(Path(__file__)),same_payload_crc32=True,passed=overall))
    print(folder.name,"PASS" if overall else "UNMET")
    return 0 if overall else 1
if __name__=="__main__":
    i=sys.argv.index("--strip")
    raise SystemExit(main(sys.argv[1:i],sys.argv[i+1:]))
