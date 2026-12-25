"""Only the 10 Parcel3D train shapes. Compare the two numeric implementations on identical FPGA-style inputs."""
from pathlib import Path
from datetime import datetime
import sys,json,time,argparse,os
from test_contest_locator import GROUPS,CACHE,TRAIN,ROOT,sha,np,cv2
from udp_contest_v9 import reliable
from temporal_v7 import measurement_gate
from metrology_v9 import measure_box_v9
from contest_geometry_v9 import box_pose
from test_rigid_kernels import check
OUT=ROOT/"verification/board_test_kit/results_v9"
LEVELS={500:1.,1000:1.5,2000:2.,3000:3.}
HERE=Path(__file__).resolve()


def sources():
    names=("metrology_v9","observed_cuboid_v9","outline_statistics_v9","rigid_kernels_v9",
           "contour_psf_v9","contour_likelihood_v9","surface_geometry_v7","plane_alignment_v9","desk_contrast_v9",
           "metrology_v6","silhouette_v71","temporal_v7","plane_model_v7","udp_contest_v9","contest_geometry_v9")
    files=[HERE,HERE.with_name("test_rigid_kernels.py"),HERE.with_name("test_contest_locator.py")]
    files+=[ROOT/"software/host_pc"/(n+".py") for n in names]
    return {p.relative_to(ROOT).as_posix():sha(p) for p in files}


def manifests():
    keys={p.parent.name for p in TRAIN.glob("*/annotations.json")}
    if len(keys)!=10:raise ValueError("training shapes")
    groups={}
    for group in GROUPS:
        meta=CACHE/group/"cases.json"
        records=json.loads(meta.read_bytes())
        rows=records["rows"]
        if records["group"]!=group or len(rows)!=40 or {r["info"]["scene"] for r in rows}!=keys:
            raise ValueError("development only")
        groups[group]=(sha(meta),rows)
    return groups


def inputs(group,i,item):
    name=f"view_{i:03d}.npz"
    p=CACHE/group/name
    if group not in GROUPS or name!=item["file"] or sha(p)!=item["sha256"]:raise ValueError("development input")
    with np.load(p,allow_pickle=False) as raw:
        c,q=raw["conf"],raw["q"]
        # Match the station input mask; never synthesize depth from an image or use scene truth here.
        return raw["left"],raw["right"],np.where(reliable(q,c),q,65535).astype("<u2"),c


def estimate(data,cam,cached):
    L,R,q,c=data
    start=time.perf_counter_ns()
    cpu=time.process_time_ns()
    out=measure_box_v9(L,R,q,conf_u8=c,**cam,numeric='cached' if cached else 'reference')
    gate=measurement_gate(out,q.shape)
    model=dict(solved=bool(out["valid"]),released=bool(gate.get("valid") and out.get("publishable")),
               reject=gate.get("reject_reason"),veto=out.get("fit",{}).get("veto",[]))
    if model["solved"]:
        model["dims"]=[float(out[k]) for k in ("L_mm","W_mm","H_mm")]
        model["center"]=box_pose(out,cam)["xyz_mm"]
    model.update(cpu_ms=(time.process_time_ns()-cpu)*1e-6,wall_ms=(time.perf_counter_ns()-start)*1e-6)
    return model


def score(record,info):
    if not record["solved"]:return None
    dims=np.array(record["dims"])
    truth=np.array(info["truth"])
    truth=np.r_[np.sort(truth[:2])[::-1],truth[2]]
    err=np.abs(np.r_[dims,np.prod(dims)]/np.r_[truth,np.prod(truth)]-1)*100
    return dict(pct=err.tolist(),passed=bool(np.max(err)<LEVELS[info["z"]]))


def aggregate(rows):
    n=len(rows)
    result={"n":n}
    for mode in ("reference","cached"):
        v=[row[mode] for row in rows]
        t=lambda k:np.round(np.percentile([r[k] for r in v],[50,90]),3).tolist()
        passed=lambda r:r["solved"] and r["score"]["passed"]
        result[mode]=dict(solved=sum(r["solved"] for r in v),within=sum(passed(r) for r in v),
            released=sum(r["released"] for r in v),correct=sum(r["released"] and passed(r) for r in v),
            wrong=sum(r["released"] and not passed(r) for r in v),cpu_ms=t("cpu_ms"),elapsed_ms=t("wall_ms"))
    changes=[]
    max_delta=max_center=0.
    times=[]
    for row in rows:
        a,b=row["reference"],row["cached"]
        if b["cpu_ms"]>0:times.append(a["cpu_ms"]/b["cpu_ms"])
        if a["solved"] and b["solved"]:
            delta=max(abs(np.subtract(a["dims"],b["dims"])))
            if a["released"] or b["released"]:
                max_delta=max(max_delta,delta)
                max_center=max(max_center,np.linalg.norm(np.subtract(a["center"],b["center"])))
        if any(a[k]!=b[k] for k in ("solved","released","veto","reject")) or (
            a["solved"] and a["score"]["passed"]!=b["score"]["passed"]):
            changes.append(row["index"])
    result.update(status_changes=changes,max_output_delta_mm=float(max_delta),max_center_delta_mm=float(max_center),
                  cpu_ratio=round(float(np.median(times)),3))
    return result


def run(short):
    src=sources()
    cases=manifests()
    report={}
    # Warm both implementations once, then alternate the order by view.
    _,items=cases["near_vga"]
    warm=inputs("near_vga",0,items[0])
    for cached in (False,True):estimate(warm,items[0]["cam"],cached)
    for group,(digest,items) in cases.items():
        rows=[]
        for i in ((2,11,22) if short else range(40)):
            item=items[i]
            data=inputs(group,i,item)
            row=dict(index=i,sha256=item["sha256"],z=item["info"]["z"])
            for fast in ((False,True) if i%2==0 else (True,False)):
                row["cached" if fast else "reference"]=estimate(data,item["cam"],fast)
            for mode in ("reference","cached"):
                row[mode]["score"]=score(row[mode],item["info"])
            rows.append(row)
            if not short and (i+1)%10==0:print(datetime.now(),group,i+1,flush=True)
        report[group]=dict(input_hash=digest,rows=rows,summary=aggregate(rows))
        print(group,report[group]["summary"],flush=True)
    if src!=sources():raise ValueError("source change")
    if short:return
    p=OUT/("fit_numeric_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    with p.open("x",encoding="utf8") as f:
        json.dump(dict(training_only=True,source=src,groups=report),f,indent=2,allow_nan=False)
    print(p)
    verify(p)


def verify(path):
    d=json.loads(Path(path).read_bytes())
    if d.get("training_only")!=True or d["source"]!=sources():raise ValueError("version")
    counts=[]
    for k,(dg,items) in manifests().items():
        g=d["groups"][k]
        if g["input_hash"]!=dg or len(g["rows"])!=40:raise ValueError(k)
        for i,(r,item) in enumerate(zip(g["rows"],items)):
            if (r["index"],r["sha256"],r["z"])!=(i,item["sha256"],item["info"]["z"]):raise ValueError("row")
            if sha(CACHE/k/f"view_{i:03d}.npz")!=r["sha256"]:raise ValueError("source")
            for mode in ("reference","cached"):
                if score(r[mode],item["info"])!=r[mode]["score"]:raise ValueError("metrics")
        result=aggregate(g["rows"])
        if result!=g["summary"]:raise ValueError("statistics")
        counts.append(result)
    equivalent=all(not g["status_changes"] and max(g["max_output_delta_mm"],g["max_center_delta_mm"])<.01 for g in counts)
    print("Checked 120 train observations. Same gates + <0.01 mm =",equivalent)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--short",action="store_true")
    parser.add_argument("--check",type=Path)
    a=parser.parse_args()
    cv2.setNumThreads(1)
    if a.check:verify(a.check)
    else:check();run(a.short)
