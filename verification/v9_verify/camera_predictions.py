"""Offline geometric predictions from paired TRAIN rasters. No scoring in this process."""
from transfer_depth import (audit as verify_pixels,sha,save,ROOT,SIM,np,cv2,datetime,Path,json,check,hashes as depth_sources)
from transfer_train import audit as verify_images
from object_transfer import hashes as original
from panel_measure_v9 import estimate
from metrology_v9 import measure_box_v9
from contest_thin_surface_v9 import locate
from contest_geometry_v9 import box_pose
from contest_record_v9 import dump
from contest_precision_v9 import screen
from support_refit_v9 import diagnostic
from contest_decision_v9 import verify,decide
from udp_contest_v9 import reliable
import math,argparse,re
HERE=Path(__file__).resolve()


def hashes():
    files=[HERE]+[ROOT/"software/host_pc"/(name+".py") for name in ("panel_measure_v9","metrology_v9","contest_geometry_v9",
           "panel_pose_v9","facet_tilt_v9","face_witness_v9","tangent_cuboid_v9","crease_support_v9",
           "visible_faces_v9","observed_cuboid_v9","rigid_kernels_v9","temporal_v7","plane_model_v7")]
    return {**depth_sources(),**original(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def to_station(m,images,q,c,cam):
    gate=screen(m,q.shape)
    if "reason" in gate:return dict(reason=gate["reason"])
    try:stage=diagnostic(*images,q,c,cam,m)
    except (ValueError,np.linalg.LinAlgError,cv2.error):return dict(reason="no_registered_support")
    fit,quality=decide(m,stage,cam,q.shape)
    if fit is None:return dict(reason=quality["reason"])
    dims=[fit[k] for k in ("L_mm","W_mm","H_mm")]
    verify(quality,dims,cam)
    return dict(dimensions_mm=dims,volume_cm3=math.prod(dims)/1000.,quality=quality,**box_pose(fit,cam))


def predict(left,right,raw,c,cam):
    pos=locate(raw,c,cam,(left,right))
    pos.pop("ms",None)
    q=np.where(reliable(raw,c),raw,65535).astype("<u2")
    try:primary=measure_box_v9(left,right,q,conf_u8=c,numeric="cached",**cam)
    except (np.linalg.LinAlgError,ValueError,cv2.error,FloatingPointError) as e:
        primary=dict(valid=False,reject_reason=str(e))
    try:meter=to_station(primary,(left,right),q,c,cam)
    except (np.linalg.LinAlgError,ValueError,cv2.error,FloatingPointError) as e:meter=dict(reason=str(e))
    measured=(primary["plane_n"],primary["plane_d"],primary["desk_noise_px"]) if primary.get("valid") else None
    panel=estimate(left,right,q,c,cam,measured)
    return json.loads(dump(dict(position=pos,fit=meter,primary=primary,panel=panel)))


def read_pair(dir,src,name):
    with np.load(SIM/src/name,allow_pickle=False) as a,np.load(dir/name,allow_pickle=False) as b:
        return a["left"],a["right"],b["q"],b["conf"]


def inference(folder,work,run=False):
    check(work.resolve().parent==SIM and re.fullmatch(r"camera_predictions_\d{8}_\d{6}_\d{6}",work.name),"destination")
    depth=verify_pixels(folder)
    design=verify_images(SIM/depth["source"])["design"]
    camera=design[0]["cam"]
    check(all(m["cam"]==camera for m in design),"expected common calibration")
    old=hashes()
    files={}
    for name,row in depth["files"].items():
        path=work/(Path(name).stem+".json")
        if run:
            pred=predict(*read_pair(folder,depth["source"],name),camera)
            save(path,pred)
        else:
            pred=json.loads(path.read_bytes())
        check(set(pred)=={"position","fit","primary","panel"},"missing response")
        if "quality" in pred["fit"]:verify(pred["fit"]["quality"],pred["fit"]["dimensions_mm"],camera)
        files[name]=dict(input=row,output=sha(path))
        if run and len(files)%12==0:print(datetime.now(),len(files),flush=True)
    check(old==hashes() and len(files)==120,"changed inference")
    return dict(train_only=True,physical=False,blind_access=False,inputs=folder.name,images=depth["source"],
                camera=camera,depth=sha(folder/"depth.json"),sources=old,files=files)


def audit(d):
    data=json.loads((d/"predictions.json").read_bytes())
    check(data==inference(SIM/data["inputs"],d),"changed predictions")
    return data


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    mode=cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--folder",type=Path)
    mode.add_argument("--check",type=Path)
    args=cli.parse_args()
    cv2.setNumThreads(1)
    if args.check:d=args.check
    else:
        d=SIM/("camera_predictions_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        d.mkdir()
        print(d,flush=True)
        save(d/"predictions.json",inference(args.folder,d,True))
    audit(d)
    print("PASS TRAIN camera predictions",d,sha(d/"predictions.json"))
