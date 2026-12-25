"""Indexed, read-only access to explicitly saved OSC9 VGA observations.

This module never opens a network, a serial port or a camera. Session
consistency, calibration identity and every original packet are rechecked.
Neither transport quality nor field accuracy is certified by a review.
"""
import json,hashlib,re
from pathlib import Path
from contest_audit_v9 import verify
from contest_record_v9 import sample_id,receipt,verify_sample
from contest_geometry_v9 import camera_ok
from foreground_bundle_v9 import original
from raw_surface_v9 import require
from udp_contest_v9 import Profile

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def safe_child(root,name):
    """Resolve existing direct children only, including on Windows."""
    p=root/name
    require(not p.is_symlink() and p.name==name and p.resolve(strict=True).parent==root,
            "escaped_session")
    return p

def checked(root):
    root=Path(root).resolve(strict=True)
    for name in ("profile.json","summary.json","frames.jsonl","actions.jsonl"):safe_child(root,name)
    proof=digest(root/"summary.json")
    audit=verify(root)
    cfg=json.loads((root/"profile.json").read_bytes())
    cam=cfg["camera"]
    camera_ok(cam)
    p=Profile(**cfg["profile"])
    require(cfg["mode"]=="calibrated" and p.calib_id>0 and audit["calib_id"]==p.calib_id and
            (p.width,p.height)==(640,480),"calibration_required")
    frames=[json.loads(t) for t in (root/"frames.jsonl").read_bytes().splitlines()]
    order={sample_id(r):i for i,r in enumerate(frames)}
    require(len(order)==len(frames),"nonunique_frame")
    samples={}
    def add(folder,base,kind,expected=None):
        require(bool(re.fullmatch(r"pair_[0-9a-f]{8}_[0-9a-f]{16}",base)),"bad_sample_name")
        info=safe_child(folder,base+".json")
        raw=safe_child(folder,base+".osc9")
        meta=verify_sample(info)
        frame=sample_id(meta)
        require(frame in order and receipt(meta)==receipt(frames[order[frame]]) and
                (expected is None or frame==tuple(expected)),"unbound_observation")
        require(base==f"pair_{frame[3]:08x}_{frame[4]:016x}","wrong_frame_name")
        require((meta["calib_id"],meta["cfg_epoch"],meta["flags"])==(p.calib_id,p.epoch,p.flags|1),
                "changed_camera")
        cert=meta["certificate"]
        require(abs(meta["dline"])<=1 and min(cert["line_l"],cert["line_r"])>=16 and
                abs(cert["line_l"]-cert["line_r"])<=4 and
                abs(cert["dt_cyc"])<=min(cert["line_l"],cert["line_r"]),"skewed_input")
        entry=dict(kind=kind,metadata=info.relative_to(root).as_posix(),metadata_sha=digest(info),
                   raw_sha=meta["sha256"],frame_key=list(frame))
        if frame in samples:require(samples[frame]["raw_sha"]==entry["raw_sha"],"diverging_archives")
        else:samples[frame]=entry
    for s in (root/"actions.jsonl").read_bytes().splitlines():
        e=json.loads(s)
        kind=e["kind"]
        if kind=="saved":add(root,e["name"],kind)
        if kind=="saved_foreground":
            folder=safe_child(root,e["directory"])
            paths=list(folder.glob("pair_*.json"))
            require(len(paths)==1,"ambiguous_foreground")
            add(folder,paths[0].stem,kind,e["frame_key"])
        if kind=="saved_model":
            folder=safe_child(root,e["directory"])
            model=json.loads(safe_child(folder,"model.json").read_bytes())
            for name,key in zip(model["samples"],model["box"]["frame_keys"],strict=True):
                add(folder,name,kind,key)
    require(samples and proof==digest(root/"summary.json"),"no_bound_pairs")
    return dict(source=cfg["source"],camera=cam,camera_inputs=cfg["input_hashes"],audit=audit,
                session_sha=proof,entries=[samples[k] for k in sorted(samples,key=order.get)])

def decode(root,entry):
    p=Path(root).resolve(strict=True)
    parts=Path(entry["metadata"]).parts
    require(1<=len(parts)<=2,"bad_sample_path")
    for name in parts:p=safe_child(p,name)
    require(p.suffix==".json" and digest(p)==entry["metadata_sha"],"changed_receipt")
    raw=safe_child(p.parent,p.stem+".osc9").read_bytes()
    data=verify_sample(p)
    require(list(sample_id(data))==entry["frame_key"] and
            hashlib.sha256(raw).hexdigest()==entry["raw_sha"]==data["sha256"],"changed_pair")
    f=original(data,raw)
    return tuple(f[k] for k in ("left","right","disp_q","conf"))
