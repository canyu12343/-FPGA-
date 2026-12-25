"""Camera influence audit for a replayed physical-profile session, no new measurements."""
import argparse
from train_io import np, ROOT, OUT, Path, require, sha, stamp, store, get
from calibration_rays import lens, params, audit
from pose_influence import run
from review_v10 import FIELDS, session
from sampled_mesh_v10 import VERTEX
from camera_envelope_v9 import KEYS

def bind(fit,manifest):
    require(len(manifest["camera_inputs"])==3 and manifest["camera_inputs"][1]==fit["calibration"],
            "different_raw_calibration")
    require(tuple(fit["shape"])==(640,480) and fit["n"]==len(fit["folds"])==len(fit["trials"])>=15,
            "wrong_calibration_population")
    master=lens(fit["nominal"])
    require(np.allclose(params(master),[manifest["camera"][k] for k in KEYS],atol=1.e-5,rtol=1.e-7),
            "different_rectified_camera")
    return master,[lens(p) for p in fit["folds"]]

def examine(pair,master,folds,shape):
    data=get(pair/"review.json")
    require(not data["official_measurement"] and data["context"]["scope"]=="session" and
            np.allclose(params(master),[data["camera"][k] for k in KEYS],atol=1.e-5,rtol=1.e-7),"wrong_pair")
    result=dict(raw=data["inputs_sha"],review=sha(pair/"review.json"))
    # These are sensitivity diagnostics at fixed visible point IDs and fixed
    # weights. They cannot promote a localization or adjust any Q6 code.
    def evaluate(x,w=None):
        try:return audit(x,master,folds,shape,w)
        except ValueError as exc:return dict(unavailable=str(exc))
    if data["weighted"]:
        raw=(pair/"points.ply").read_bytes().split(b"end_header\n",1)[1]
        v=np.frombuffer(raw,VERTEX)
        w=np.frombuffer((pair/"support.bin").read_bytes(),FIELDS)["weight"]
        require(len(v)==len(w)==data["raw_vertices"] and len(w)>8 and
                np.allclose(w@v["xyz"].astype(float),data["position"]["position"]["xyz_mm"],
                            rtol=8.e-8,atol=1.e-5),"invalid_3d_support")
        result["visible"]=evaluate(v["xyz"],w)
    geom=data["shape"]
    model=geom.get("candidate") or geom.get("station")
    if model:
        x=model["corners_xyz_mm"]
        require(len(x)==8,"missing_corners")
        result["extrapolated_corners"]=evaluate(x)
    return result

def analyze(calibration,root,folder):
    # Check archived packets and reconstruct all products before reading them.
    manifest=session(root,folder,check=True)
    fit=run(calibration)
    master,folds=bind(fit,manifest["source"])
    rows=[]
    for entry in manifest["results"]:
        path=folder/entry["folder"]
        require(all(sha(path/k)==d for k,d in entry["files"].items()),"review_changed")
        rows.append(examine(path,master,folds,fit["shape"]))
    return dict(conditional=True,changes_measurements=False,physical_accuracy_established=False,rows=rows,
                calibration_check=fit,manifest_sha=sha(folder/"index.json"),code=sha(Path(__file__)))

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    for name in ("calibration","session","review"):cli.add_argument(name,type=Path)
    args=cli.parse_args()
    result=analyze(args.calibration,args.session,args.review)
    path=OUT/f"calibration_review_{stamp()}.json"
    print(path,store(path,result))
