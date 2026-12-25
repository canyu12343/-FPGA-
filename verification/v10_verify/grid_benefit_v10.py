"""Optical self-consistency before/after a vertical-only diagnostic grid.

These criteria select a reversible diagnostic preview on the SAME camera
pair. They do not qualify range, dimensions, object recognition or sensor
calibration. Empty, very dark, or poorly matched observations cannot pass.
All inputs are numeric records only.
"""
from row_station import (audit,ARCHIVE,json,sha,Path,sys,need,re,np,datetime,save)
from vertical_probe_v10 import (folder,describe,reg,signature,audit as audit_old)
from live_rate import BASE
from camera_board import path

def control(name):
    need(re.fullmatch(r"row_camera[1-9]\d*",name),"identity control name")
    d=folder(name)
    f=d/"summary.json"
    a=json.loads(f.read_bytes())
    need(not a["metric"] and not a["applied"] and not a["raster_saved"]
         and a["solver"]==sha(Path(reg.__file__)) and a["reader"]==signature()
         and a["controller"]==sha(Path(__file__).with_name("vertical_probe_v10.py")),"control version")
    r=audit_old(a["session"])
    need(not r["error"] and r["source"]=="udp_headless" and r["inputs"]==a["receipt"],"control wire audit")
    records=[json.loads(t) for t in (BASE/a["session"]/"frames.jsonl").read_bytes().splitlines()]
    ids={(t["frame_id"],t["certificate"]["tick"],t["crc32"]) for t in records
         if t["calib_id"]==0 and t["cfg_epoch"]==1}
    rows=a["first_records"]+a["second_records"]
    keys=[(t["frame"],t["tick"],t["crc"]) for t in rows]
    need(len(set(keys))==len(keys) and set(keys)<=ids,"off-wire control")
    return rows,sha(f)

def score(rows):
    r=describe(rows)
    # Include zero support in the population instead of discarding it.
    # Matched feature sites are texture-selected, never geometric truth.
    for layer in ("reliable","refined","overlay"):
        v=[q for q in rows if q["usable"]]
        points=sum(q.get("points",0) for q in v)
        count=sum(q[layer]["n"] for q in v if layer in q)
        hits=sum(round(q[layer]["under2"]*q[layer]["n"]) for q in v if layer in q)
        r[layer+"_all"]=dict(eligible=points,n=count,hits=hits,
            conditional=hits/count if count else 0.,per_candidate=hits/points if points else 0.)
    vals=[q["aligned_abs"] for q in rows if "aligned_abs" in q]
    r["redetected"]=len(vals)
    if vals:r["after_px"]=np.median(vals,axis=0).tolist()
    return r

def compare(a,b):
    enough=all(t["n"]>=15 and t["usable"]>=.8*t["n"] and
               t["reliable_all"]["eligible"]>=900 for t in (a,b))
    matched=(enough and abs(b["raw_abs"][2]-a["raw_abs"][2])<.75 and
             abs(b["raw_abs"][1]-a["raw_abs"][1])<.5)
    improved=(matched and b["redetected"]>=.8*b["n"] and
         b["after_px"][2]<=min(.65,b["raw_abs"][2]*.5) and
         b.get("residual_px",[99]*3)[2]<=.65)
    supported=(enough and b["reliable_all"]["conditional"]>=a["reliable_all"]["conditional"]+.02 and
         b["reliable_all"]["per_candidate"]>a["reliable_all"]["per_candidate"] and
         b["overlay_all"]["per_candidate"]>a["overlay_all"]["per_candidate"])
    return dict(enough=enough,similar_raw_residuals=matched,vertical=improved,
                supported=supported,preview_benefit=improved and supported,metric=False)

def run(reference,session):
    old,control_hash=control(reference)
    source=audit(session)
    need(not source["error"] and source["validated"]>=301 and not source["metric"],"bad measurement")
    j=source["joined"]
    need(j and j["confirmed"] and j["checked"]>=15,"unconfirmed frame pairs")
    root=ARCHIVE/session
    fresh=json.loads((root/"observations.json").read_bytes())["obs"]
    need(bool(fresh),"no observations")
    grid=json.loads((path(source["run"])/"row.json").read_bytes())["grid"]
    a,b=score(old),score(fresh)
    gates=compare(a,b)
    out=ARCHIVE/("benefit_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    save(out,dict(reference=reference,control_hash=control_hash,session=session,entry=sha(Path(__file__)),
        source=sha(root/"summary.json"),grid=grid["grid"],before=a,after=b,gates=gates))
    print(out.name,sha(out),gates)
    for t in (a,b):
        print(t.get("raw_abs"),t.get("after_px"),t["reliable_all"],t["overlay_all"])
    need(gates["preview_benefit"],"insufficient optical support, keep diagnostic fallback")
if __name__=="__main__":run(*sys.argv[1:])
