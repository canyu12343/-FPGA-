"""Reproducible CPU job for post-matching temporal selection.

Export only a small software subset and derived synthetic TRAIN camera parameters.
No physical images, capture IDs, raw annotations, profile, network or tool binaries.
"""
from pathlib import Path
import ast,io,hashlib,json,re,zipfile,argparse
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
OUT=ROOT/"verification/board_test_kit/results_v9/dot"
SIM=ROOT/".sim_out/v9"
TRAIN=SIM/"pose_train/pack01/design.json"
TRAIN_SHA="c52accdb41c1b5364502442690ae738ac8497d5a1f747bee2d6b9dec91cb7e7d"
GEOMETRY="""contest_decision_v9 contest_precision_v9 contour_likelihood_v9 contour_psf_v9 cuboid_solver_v7
desk_contrast_v9 desk_registration_v9 edge_bundle_v9 metrology_v9 observed_cuboid_v9 outline_statistics_v9
plane_alignment_v9 plane_model_v7 rigid_kernels_v9 silhouette_v71 support_refit_v9 surface_geometry_v7
temporal_v7 temporal_order_v9""".split()


def sha(data):return hashlib.sha256(data).hexdigest()
def encode(data):return json.dumps(data,separators=(",",":"),sort_keys=True,allow_nan=False).encode()
def require(v,s):
    if not v:raise ValueError(s)


def plans(zone):
    require(sha(TRAIN.read_bytes())==TRAIN_SHA,"different train poses")
    train=json.loads(TRAIN.read_bytes())["training"]
    require(len(train)==80,"shapes")
    result=[]
    for a in train:
        near=a["z"]<=1000
        if zone!=("near" if near else "far"):continue
        design={k:a[k] for k in ("dims","z","pitch","seed","yaw","du","dv","blur","gain","epiy")}
        w,h=a["size"]
        design.update(du=a["du"]*640./w,dv=a["dv"]*480./h,size=[640,480],
                      cam=dict(fx=586.,fy=586.,cx=317.75,cy=241.5,baseline_mm=30.4,d_cx=.1875))
        for look in ("white","carton"):result.append(dict(design=design,finish=look))
    require(len(result)==80 and len({r["design"]["seed"] for r in result})==40,"bad partition")
    return result


def extract(path,names,prefix):
    src=path.read_text(encoding="utf-8-sig")
    functions={d.name:ast.get_source_segment(src,d) for d in ast.parse(src).body
               if isinstance(d,ast.FunctionDef) and d.name in names}
    return (prefix+"\n"+"\n\n".join(functions[k] for k in names)+"\n").encode("utf8")


def sources(zone):
    pc=ROOT/"software/host_pc"
    py=ROOT/"verification/sim_python"
    payload={"software/host_pc/"+k+".py":(pc/(k+".py")).read_bytes() for k in GEOMETRY}
    for k in ("stereo_golden","stereo_v5_golden","stereo_v6_golden"):
        payload["verification/sim_python/"+k+".py"]=(py/(k+".py")).read_bytes()
    payload["software/host_pc/metrology_v6.py"]=extract(pc/"metrology_v6.py",["canonicalize_pair"],"import numpy as np")
    payload["software/host_pc/udp_contest_v9.py"]=extract(pc/"udp_contest_v9.py",["reliable"],"")
    payload["projections.py"]=extract(HERE/"placement_matrix.py",
         ["box","trace","pattern","rgb_luma","observation"],"import numpy as np\nimport cv2")
    payload["cloud_temporal.py"]=(HERE/"cloud_temporal.py").read_bytes()
    payload["poses.json"]=encode(plans(zone))
    for k,v in payload.items():
        require(not re.search(rb'(?i)[A-Z]:[\\/]|01_code|blind_eval|teammate_field_kit|datasets_external|@gmail\.com|PRIVATE KEY|canyu12343',v),"private data "+k)
        if k.endswith(".py"):compile(v,k,"exec")
    payload["job.json"]=encode(dict(zone=zone,source="synthetic_train_only",files={k:sha(v) for k,v in payload.items()}))
    return payload


def prepare(zone):
    payload=sources(zone)
    pack=io.BytesIO()
    with zipfile.ZipFile(pack,"w") as writer:
        for k,v in sorted(payload.items()):
            i=zipfile.ZipInfo(k,date_time=(2026,1,1,0,0,0))
            writer.writestr(i,v,compress_type=zipfile.ZIP_DEFLATED,compresslevel=8)
    body=pack.getvalue()
    name="PG200_order_"+zone+"_"+sha(body)[:12]
    path=OUT/(name+".zip")
    if not path.is_file():
        with path.open("xb") as fp:fp.write(body)
    require(path.read_bytes()==body,"changed zip")
    stage=SIM/name
    stage.mkdir(exist_ok=True)
    for k,v in payload.items():
        dest=stage/k
        dest.parent.mkdir(exist_ok=True)
        if not dest.exists():
            with dest.open("xb") as fp:fp.write(v)
        require(dest.read_bytes()==v,"changed job")
    print(path,sha(body),len(body),sha(payload["job.json"]))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("zone",choices=("near","far"))
    prepare(p.parse_args().zone)
