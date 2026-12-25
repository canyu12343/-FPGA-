"""Offline double check of the visible centroid for U/V exports.

This code does not replay a source as a live frame. It checks the parent
session, recomputes one frozen estimate per recorded event, then checks the
parent again. It never modifies the source or declares field accuracy.
"""
from pathlib import Path
from dataclasses import dataclass
import json,argparse
from foreground_bundle_v9 import digest,original,validate_frame
from raw_surface_v9 import require
from centroid_review_v9 import METHOD,check_result,estimate_center
from panel_preview_v9 import raster
from contest_record_v9 import sample_id,verify_sample,dump


@dataclass(frozen=True,eq=False)
class SecondOpinion:
    frame:dict
    region:object
    payload:str

    def select(self,frame,region,cam):
        require(frame is self.frame and region is self.region,"different_display_input")
        region.check(frame,cam)
        return check_result(json.loads(self.payload),region.location,cam)


def compute(frame,region,lock):
    images=raster(frame,region,lock)
    v=estimate_center(images,lock.cam,region.location)
    if "reason" in v:raise ValueError(v["reason"])
    check_result(v,region.location,lock.cam)
    lock.check()
    return SecondOpinion(frame,region,dump(v))


def inputs():
    root=Path(__file__).parent
    keys=("position_review_v9","centroid_review_v9","area_center_v9","tangent_cuboid_v9",
          "surface_compete_v9","surface_select_v9","contest_geometry_v9","udp_contest_v9",
          "rigid_kernels_v9","silhouette_v71","foreground_bundle_v9","contest_audit_v9")
    return {k:digest((root/(k+".py")).read_bytes()) for k in keys}


def review(folder):
    from contest_audit_v9 import verify
    root=Path(folder).resolve(strict=True)
    pinned=inputs()
    proof=digest((root/"summary.json").read_bytes())
    audit=verify(root)
    require(audit["foreground_exports"]>0,"no_foreground_evidence")
    result=[]
    for line in (root/"actions.jsonl").read_bytes().splitlines():
        event=json.loads(line)
        if event["kind"]!="saved_foreground":continue
        path=root/event["directory"]
        data=(path/"foreground.json").read_bytes()
        require(digest(data)==event["sha256"],"changed_foreground_export")
        item=json.loads(data)
        loc=item["location"]
        cam=item["camera"]
        file,=path.glob("pair_*.json")
        meta=verify_sample(file)
        require(sample_id(meta)==tuple(event["frame_key"]),"changed_source")
        validate_frame(meta,loc,cam)
        src=original(meta,file.with_suffix(".osc9").read_bytes())
        proposal=estimate_center(tuple(src[k] for k in ("left","right","disp_q","conf")),cam,loc)
        if "xyz_mm" in proposal:check_result(proposal,loc,cam)
        result.append(dict(frame_key=event["frame_key"],original_xyz_mm=loc["xyz_mm"],
                           decision=proposal,manifest=event["sha256"]))
    require(audit==verify(root) and audit["foreground_exports"]==len(result) and
            proof==digest((root/"summary.json").read_bytes()) and inputs()==pinned,"changed_session")
    return dict(method=METHOD,kind="frozen_visible_centroid_review",source=audit["source"],
                sources=pinned,session=proof,field_verified=False,records=result)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("session",type=Path)
    p.add_argument("--out",type=Path)
    args=p.parse_args()
    record=review(args.session)
    body=(json.dumps(record,indent=2,allow_nan=False)+"\n").encode()
    if args.out:
        require(not args.out.resolve().is_relative_to(args.session.resolve()),"separate_evidence_folder_required")
        with args.out.open("xb") as f:f.write(body)
        print(args.out,digest(body))
    else:print(body.decode())

