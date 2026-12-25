"""Session provenance for OSC9. The older receipt types remain readable."""
from pathlib import Path
import json,hashlib
from contest_record_v9 import Session as Legacy,dump
from contest_decision_v9 import POLICY
from surface_ops_v9 import native,check,DLL,PIN

ROOT=Path(__file__).resolve().parent
MODULES=("contest_station_v9","station_session_v9","contest_geometry_v9","contest_measure_v9",
         "contest_decision_v9","contest_precision_v9","metrology_v9","support_refit_v9",
         "surface_sparse_v9","surface_realtime_v9","surface_window_v9","surface_ops_v9","surface_stream_v9")
PREFIX="OSC9-5"


def implementations(name,version=PREFIX):
    files=MODULES+(("surface_consensus_v9",) if name in ("q6_consensus_v9.6","q6_compete_v9.8") else ())
    if name=="q6_compete_v9.8":
        if version!=PREFIX:raise ValueError("unknown_location_method")
        files+=("surface_compete_v9","contest_surface_v9","tangent_cuboid_v9","udp_contest_v9")
    if version==PREFIX:files+=("station_motion_v9","temporal_v7","observation_map_v9","plane_model_v7")
    elif version!="OSC9-4":raise ValueError("unknown_session_format")
    if name not in ("q6_binocular_v9.5","q6_consensus_v9.6","q6_compete_v9.8"):raise ValueError("unknown_location_method")
    return {m:hashlib.sha256((ROOT/(m+".py")).read_bytes()).hexdigest() for m in files}


def provenance(name):
    from station_motion_v9 import MODE
    kernel=native()
    if kernel is not None:check()
    return dict(detector=name,location_kernel="win64" if kernel is not None else "reference",
                surface_cpp_sha256=PIN,library_sha256=hashlib.sha256(DLL.read_bytes()).hexdigest() if kernel else None,
                sources=implementations(name),measurement_policy=POLICY,static_check=MODE)


class Session(Legacy):
    """Run only on the folder just reserved by new_run. Never reopen an old session."""
    def __init__(self,folder,profile,lock,source="offline_test",*,detector=None):
        if source=="offline_test":
            super().__init__(folder,profile,lock,source)
            return
        folder=Path(folder)
        if not folder.is_dir() or folder.is_symlink() or any(folder.iterdir()):
            raise ValueError("require_empty_session")
        if bool(lock)!=bool(profile.calib_id):raise ValueError("inconsistent_session_mode")
        if lock is not None:
            lock.check()
            if (lock.profile.calib_id,lock.profile.epoch)!=(profile.calib_id,profile.epoch):
                raise ValueError("inconsistent_optical_profile")
        signature=provenance(detector) if lock else None
        super().__init__(folder,profile,lock,source)
        if signature is None:return
        try:
            p=folder/"profile.json"
            cfg=json.loads(p.read_bytes())
            if (cfg["format"],cfg["measurement_policy"])!=("OSC9-3",POLICY):
                raise ValueError("unexpected_profile")
            cfg.update(format=PREFIX,processing=signature)
            temporary=folder/"profile.pending"
            with temporary.open("x",encoding="utf-8") as stream:stream.write(dump(cfg)+"\n")
            temporary.replace(p)
        except Exception:
            self.log.close()
            self.events.close()
            raise

