"""Read only local OSC9 empty and development groups. No truth is used here."""
import argparse
import re
from hallway_capture import RESULTS,sha,Path,np,cv2,json,require,linked,EYES,N,assess,names


def local(p):
    require(p.resolve()==p and not p.is_symlink(),"redirected path")
    return p


def excluded_empty(group,meta,digest):
    """Recognise an occupied reference without rewriting a raw burst or excluding a box."""
    folder=local(group.parent.parent/"exclusions")
    entry=local(folder/(digest+".json"))
    if not entry.exists():return False
    note=json.loads(entry.read_bytes())
    require(group.parent.name==meta["split"]==note["split"]=="empty_ref" and
            note["schema"]=="empty-reference-exclusion.v1" and
            note["meta_sha256"]==digest and note["recorded_frames"]==meta["source_ids"] and
            note["reason"]=="object_still_visible" and
            re.fullmatch("[0-9a-f]{64}",note["compared_dev_sha256"]),"wrong exclusion record")
    return True


def verify(group):
    local(group)
    p=local(group/"meta.json")
    r=json.loads(p.read_bytes())
    require(r["schema"]=="osc9.field.1" and r["source_mode"]=="osc9" and
            r["swap_lr"] is False and r["frame_numbers_verified"] is True and
            r["app_crc_checked"] is True and r["accuracy_verified"] is False and
            (r["width"],r["height"],r["n_frames"])==(640,480,N),"schema")
    split,slug=names(r["setup"],r["box_id"] or "empty",r["nominal_range_mm"] or 0,r["nominal_yaw_deg"])
    require(split==group.parent.name==r["split"] and group.name.startswith(slug+"_"),"group identity")
    exp=r["exposures"]
    require(len(exp)==N and all(linked(a,b) for a,b in zip(exp,exp[1:])) and
            r["source_ids"]==[row["frame"]["id"] for row in exp],"exposure gap")
    expected={f"{eye}_{i:02d}.png" for i in range(N) for eye in "LR"}
    require(set(r["images"])==expected and {p.name for p in group.glob("*.png")}==expected,
            "unexpected images")
    depth=r.get("native",{})
    expected_native={f"q6_conf_{i:02d}.bin" for i in range(N)} if depth else set()
    require(set(depth)==expected_native and {x.name for x in group.glob("*.bin")}==expected_native,
            "incomplete hardware data")
    for name,digest in depth.items():
        f=local(group/name)
        require(f.is_file() and f.stat().st_size==640*480*3 and sha(f)==digest,"Q6 hash")
    frames=[]
    for i,row in enumerate(exp):
        pair={}
        for eye,k in zip("LR",EYES):
            name=f"{eye}_{i:02d}.png"
            path=local(group/name)
            require(path.is_file() and sha(path)==r["images"][name],"image hash")
            im=cv2.imdecode(np.frombuffer(path.read_bytes(),dtype="u1"),cv2.IMREAD_UNCHANGED)
            require(im is not None and im.shape==(480,640) and im.dtype==np.uint8,"image shape")
            pair[k]=im
        frames.append((dict(dt=row["skew_lines"]),pair))
    stats=assess(frames)
    quality=r["quality"]
    require(stats["issue"] is None and stats["strict_still"]==quality["strict_still"] and
            all(np.allclose(stats[k],quality[k],rtol=0,atol=1.e-6) for k in
                ("mean_gray","motion_diff","clip_fraction_max","local_change")),"motion check")
    return r,sha(p)


def audit(session):
    require(bool(re.fullmatch(r"hallway_\d{8}_\d{6}",session)),"local session")
    base=local(RESULTS/session)
    require(base.is_dir(),"unknown session")
    seen=set()
    copies=set()
    count=0
    for split in ("empty_ref","dev_tune"):
        root=local(base/split)
        if not root.exists():continue
        for group in sorted(root.iterdir()):
            if not group.is_dir():continue
            r,receipt=verify(group)
            if excluded_empty(group,r,receipt):
                print(group.name,"EXCLUDED occupied reference")
                continue
            for row in r["exposures"]:
                f=row["frame"]
                key=(f["epoch"],f["cal"],int(f["tick"]),f["id"],f["crc"])
                require(key not in seen,"overlapping exposures")
                seen.add(key)
            signature=tuple(sorted(r["images"].items()))
            require(signature not in copies,"duplicate images")
            copies.add(signature)
            count+=1
            print(group.name,receipt[:12],r["source_ids"][0],r["source_ids"][-1],len(r.get("native",{})),"Q6",
                  "static-check" if r["quality"]["strict_still"] else "local-change-review")
    print("image integrity only",count,"groups,",len(seen),"pairs")
    return count


if __name__=="__main__":
    cmd=argparse.ArgumentParser(description=__doc__)
    cmd.add_argument("session")
    audit(**vars(cmd.parse_args()))
