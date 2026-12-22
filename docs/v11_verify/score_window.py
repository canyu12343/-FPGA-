"""Independent ruler join. Never import truth in the workstation or a solver."""
import argparse,csv,re
from dev_pixels import Path,RESULTS,get,np,sha,require,store,stamp
from geometry_v11.field_window import summarize,SCHEMA,SECONDS,key,crease_proof
from range_score import TARGET

COLUMNS=("station","trial","sha256","nominal_mm","L_mm","W_mm","H_mm","rig_to_center_mm")


def checked(path):
    root=path.parent
    require(root.parent==RESULTS and re.fullmatch(r"station_[0-9]{8}_[0-9]{6}_[0-9]{6}",root.name)
         and path.resolve()==path and re.fullmatch(r"trial_[a-f0-9]{12}\.json",path.name),"trial path")
    tag=path.with_suffix(".sha256")
    require(tag.resolve()==tag and tag.read_text("ascii").strip()==sha(path),"digest")
    r=get(path)
    start=root/"start.json"
    require(r["version"]==SCHEMA and r["station"]==sha(start) and r["run"]==root.name and
       r["trial"]==path.stem and r["mode"] in ("cold_live","fixed_refit","fixed_desk","carton_live") and r["end"]-r["start"]==SECONDS and
       r["verified_accuracy"] is False,"header")
    q=get(start)
    proof=q["binding"]
    require(proof["epoch"] in (92,93,94,95,96,97,98) and proof["accuracy_verified"] is False,"station")
    for item in r["frames"]+r["attempts"]:
        f=item["frame"]
        require(f["epoch"]==proof["epoch"] and f["cal"]==proof["wire_id"] and
                r["start"]<=item["arrival"]<r["end"],"wrong profile or interval")
    if r["mode"]=="fixed_desk":
        ref=r["reference"]
        require(ref and ref["empty"]["epoch"]==proof["epoch"] and ref["empty"]["cal"]==proof["wire_id"] and
                q.get("kernels",{}).get("radiometry") and ref["revision"]>0,"desk identity")
        for a in r["attempts"]:
            if a["kind"]!="rigid" or not a.get("eligible"):continue
            require(a["empty"]==ref["empty"] and a["desk_revision"]==ref["revision"] and
                (not a.get("box") or a["verified_cells"]>=4),"desk proof")
            if not a.get("box"):continue
            from geometry_v11 import bench_record
            if q.get("desk_evidence")==bench_record.ENGINE:
                require(bench_record.valid(a),"unconfirmed measurement or association")
                continue
            require(a["fit"]=="outline" and "desk_engine" not in a,"desk fit")
            if "desk_evidence" in q or "solid" in a:
                from geometry_v11.bench_monitor import confirmed
                require(q.get("desk_evidence")=="relief_wall_v1" and confirmed(a.get("solid")),
                        "unconfirmed solid")
    else:
        require(all("desk_revision" not in a for a in r["attempts"]),"mixed desk attempts")
    refit=r["mode"]=="fixed_refit"
    if refit:
        require(r["reference"] and r["reference"]["empty"]!=r["reference"]["seed"] and
            all(not t.get("eligible") or t["kind"]!="refit" or
                t.get("verified_cells",0)>=4 for t in r["attempts"]),"refit provenance")
    kind="refit" if refit else "carton" if r["mode"]=="carton_live" else "rigid"
    require(all(v["kind"] in ("fast",kind) for v in r["attempts"]),"mixed solvers")
    if kind=="carton":
        require(r["reference"] is None,"unexpected carton reference")
        kernels=q.get("kernels",{})
        voting=bool(kernels.get("support_vote"))
        require(not voting or (kernels.get("wall") and not kernels.get("island")),"inconsistent station")
        corner=bool(kernels.get("corner"))
        require(not corner or voting,"missing wall kernel")
        guarded=voting or bool(kernels.get("island"))
        for a in r["attempts"]:
            if a["kind"]!=kind:continue
            require(not a.get("skipped") or (not a.get("eligible") and not a.get("box") and
                    a["reason"]=="no_carton_attempt"),"filled missing outcome")
            if ("visibility" in a or a.get("reason")=="occluded_carton" or
                    (a.get("box") and guarded)):
                from geometry_v11.visibility import valid as valid_v,blocked
                v=a.get("visibility")
                require(guarded and a.get("eligible") and valid_v(v) and
                       blocked(v)==(a.get("reason")=="occluded_carton") and blocked(v)!=bool(a.get("box")),
                       "visibility veto mismatch")
            if "near_samples" in a or a.get("reason")=="near_surface":
                require(q.get("kernels",{}).get("support_vote") and a.get("eligible") and
                       not a.get("surface") and not a.get("box") and
                       a.get("reason") in ("occluded_carton","near_surface") and
                       type(a.get("near_samples")) is int and 1<=a["near_samples"]<=42,"invalid foreground cue")
            if ("side_witness" in a or a.get("proposal")=="measured_side" or a.get("reason")=="visible_side"):
                from geometry_v11.side_measure import face_record
                require(corner and a.get("eligible") and a.get("engine")=="native_roof" and
                        a.get("proposal")=="measured_side" and a.get("reason")=="visible_side" and
                        a.get("surface") and not a.get("box") and face_record(a.get("side_witness")) and
                        a["side_witness"]["points"]==a.get("face_points"),"invalid partial measurement")
            if "exterior" in a:
                from geometry_v11.side_measure import exterior_ok
                require(corner and a.get("box") and exterior_ok(a["exterior"]) and
                         a.get("proposal") in ("upright_votes","upright_front"),"unsupported exterior")
            if "closure" in a or "ends" in a or a.get("proposal")=="independent_side":
                from geometry_v11.side_measure import complete_record
                require(corner and a.get("box") and not any(k in a for k in ("rim_votes","support_fit")) and
                        complete_record(a) and a["closure"]["rear_cells"]==a.get("rear_cells"),
                        "missing independent side evidence")
            elif ((a.get("box") and voting) or a.get("proposal") in ("upright_votes","upright_front")
                    or any(k in a for k in ("wall","support_fit","return_face","rim_votes","top_check"))):
                from geometry_v11.return_gate import direct_record,return_record
                require(voting and a.get("box") and "visibility" in a and
                        (not corner or "exterior" in a) and
                        (direct_record(a) or return_record(a)),"incomplete upright evidence")
            if "island" in a or a.get("proposal")=="q6_island":
                from geometry_v11.island_native import valid_proposal
                require(q.get("kernels",{}).get("island") and a.get("proposal")=="q6_island"
                    and a.get("engine")=="native_roof" and a.get("box") and "crossing" in a
                    and valid_proposal(a.get("island")) and a["island"]["rear"]==a.get("rear_cells")
                    and a["island"]["support"]==a.get("face_points"),"missing Q6 region evidence")
            if a.get("box"):
                require(a["eligible"] and a["surface"] and a["reason"]=="verified_carton" and
                        a.get("rear_cells",0)>=2 and a.get("verified_cells",0)>=4 and
                        a.get("face_points",0)>=40,"carton evidence")
                if a.get("engine")=="native_roof":
                    from geometry_v11.roof_contract import valid_record
                    if q.get("kernels",{}).get("island"):
                        require(a.get("proposal") in ("light","q6_island"),"missing proposal identity")
                    require(q.get("carton_model")=="native_roof" and valid_record(a),
                       "missing rear projection or transition evidence")
                if a.get("engine") in ("native_crease","native_roof"):
                    require(q.get("kernels",{}).get("crease") and
                         (crease_proof(a["edges"]) if "edges" in a else bool(a.get("profile_reason"))),
                         "missing optical profile evidence")
    expected=summarize(r["frames"],r["attempts"],kind)
    require(set(expected["faults"])<=set(r["report"]["faults"]),"hidden fault")
    extra=set(r["report"]["faults"])-set(expected["faults"])
    require(extra<=set(["interrupted","generation_change"]),"error flags")
    expected["faults"]=r["report"]["faults"]
    require(expected==r["report"],"unverifiable totals")
    return r


def blank(folder):
    group=RESULTS/folder
    require(group.is_dir() and group.parent==RESULTS and group.resolve()==group,"station")
    rows=[]
    for file in sorted(group.glob("trial_*.json")):
        checked(file)
        rows.append([folder,file.stem,sha(file),"","","","",""])
    require(rows,"no trials")
    dest=group/("ruler_"+stamp()+".csv")
    with dest.open("x",encoding="utf-8-sig",newline="") as f:
        w=csv.writer(f)
        w.writerow(COLUMNS)
        w.writerows(rows)
    print(dest)

def evaluate(r,nominal,truth):
    goal=np.asarray(truth,float)
    require(nominal in TARGET and goal.shape==(4,) and min(goal)>0 and np.isfinite(goal).all()
                   and goal[0]>=goal[1],"truth units or order")
    threshold=TARGET[nominal]
    ref=np.r_[goal,np.prod(goal[:3])*.001]
    rows=[]
    mode=r["mode"]
    kind="refit" if mode=="fixed_refit" else "carton" if mode=="carton_live" else "rigid"
    for row in r["attempts"]:
        if row["kind"]!=kind:continue
        v=dict(id=row["frame"]["id"],accepted=False,passed=False,volume_pass=False)
        obj=row.get("box")
        if row.get("eligible") and obj is not None and not row.get("fault"):
            sides=obj["dims"]
            trial=np.r_[sides,obj["distance_mm"],obj["volume_cm3"]]
            require(np.isfinite(trial).all() and np.min(trial)>0 and
                    np.isclose(trial[4],np.prod(trial[:3])*.001),"numeric model")
            error=100.*(trial/ref-1.)
            v.update(accepted=True,measured=trial.tolist(),error_pct=error.tolist(),
                passed=bool(max(abs(error[:4]))<threshold),volume_pass=bool(abs(error[4])<threshold))
        rows.append(v)
    usable=[v for v in rows if v["accepted"]]
    rate=sum(v["passed"] for v in rows)/max(len(rows),1)
    result=dict(mode=mode,attempts=len(rows),models=len(usable),object_and_center_rate=rate,
            including_volume=sum(v["passed"] and v["volume_pass"] for v in rows),
            threshold_pct=threshold,nominal=nominal,reference=ref.tolist(),rows=rows,
            faults=r["report"]["faults"],gaps=r["report"]["gaps"])
    if usable:
        errors=np.array([v["error_pct"] for v in usable])
        result.update(median_signed_pct=np.median(errors,axis=0).tolist(),
                      p95_abs_pct=np.percentile(abs(errors),95,axis=0).tolist())
    return result

def score(path):
    require(path.resolve()==path and path.parent.parent==RESULTS and path.suffix.lower()==".csv","ruler csv")
    with path.open(encoding="utf-8-sig",newline="") as f:
        rdr=csv.DictReader(f)
        require(tuple(rdr.fieldnames)==COLUMNS,"headings")
        table=list(rdr)
    group=path.parent
    files={p.stem:p for p in group.glob("trial_*.json")}
    require(files and len(files)==len(table) and set(files)=={row["trial"] for row in table},
            "all trials in this station must be included exactly once")
    output={}
    for item in table:
        name=item["trial"]
        p=files[name]
        require(item["station"]==group.name and sha(p)==item["sha256"],"trial digest")
        record=checked(p)
        result=evaluate(record,int(item["nominal_mm"]),list(map(float,[item[k] for k in COLUMNS[-4:]])))
        output[name]=dict(result,source=sha(p))
        print(name,result["mode"],result["nominal"],"mm",result["models"],"/",result["attempts"],
              "joint",result["object_and_center_rate"],"faults",result["faults"])
    result=group/("score_"+stamp()+".json")
    store(result,dict(units="mm, cm3",order=["L","W","H","center_range","volume"],labels=sha(path),
                         code=sha(Path(__file__)),trials=output))
    print(result)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    cli=p.add_mutually_exclusive_group(required=True)
    cli.add_argument("--station")
    cli.add_argument("--csv",type=Path)
    a=p.parse_args()
    if a.station:blank(a.station)
    else:score(a.csv.absolute())
