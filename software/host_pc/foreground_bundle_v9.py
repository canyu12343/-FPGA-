"""A frozen, frame-bound foreground sample. This path does not involve cuboid fitting."""
from pathlib import Path
from dataclasses import dataclass
import hashlib,json,zlib
from raw_surface_v9 import samples,ply,require,VERSION,np
from contest_record_v9 import sample_id,save_sample,verify_sample,dump
from surface_consensus_v9 import METHOD as ORIGINAL
from surface_compete_v9 import METHOD,stripes
from udp_contest_v9 import Profile,DTYPE


def digest(buf):return hashlib.sha256(buf).hexdigest()


def sources():
    root=Path(__file__).resolve().parent
    return {n:digest((root/n).read_bytes()) for n in ("raw_surface_v9.py","foreground_bundle_v9.py")}


def source_matches(record,loc):
    if record==sources():return True
    # Original OSC9-5 exporter. Only accept this exact archived pair if the
    # extraction function is still byte-identical. Rebuild its PLY below.
    previous={"raw_surface_v9.py":"9455d6c2a17b01620fb299372965a5535e02b58633db7579c0817a5f34cfc91f",
              "foreground_bundle_v9.py":"2c22ce3d11ea0f936ec50b63484d1162726fd349bedcc95712673cfe2e42bd33"}
    return (loc.get("detector")==ORIGINAL and previous==record and
            previous["raw_surface_v9.py"]==sources()["raw_surface_v9.py"])


def verify_rows(src,loc,cam):
    if loc.get("detector")==METHOD and "row_test" in loc:
        check=loc["row_test"]
        original_box=dict(loc,box=check["previous"])
        actual=stripes(src["disp_q"],src["conf"],cam,original_box)
        require(actual==check["stats"],"different_row_support")


def capture_name(key):
    gen,_,_,i,tick,crc=key
    return f"fg_{gen:08x}_{i:08x}_{tick:016x}_{crc:08x}"


def validate_frame(f,loc,cam):
    from contest_audit_v9 import surface_evidence
    require(loc.get("detector") in (ORIGINAL,METHOD) and loc.get("kind")=="visible_surface" and loc.get("found") and
          sample_id(f)==tuple(loc["frame_key"]) and f["calib_id"]>0,"different_surface_frame")
    require((f["width"],f["height"],f["frac"])==(640,480,6) and
          f["flags"]==(Profile(640,480,f["calib_id"],f["cfg_epoch"],bool(f["flags"]&16)).flags|1),
          "wrong_raster_profile")
    c=f["certificate"]
    require(abs(f["dline"])<=1 and min(c["line_l"],c["line_r"])>=16 and abs(c["line_l"]-c["line_r"])<=4 and
            abs(c["dt_cyc"])<=min(c["line_l"],c["line_r"]),"unsynchronized")
    surface_evidence(loc,cam,c)


def original(f,raw):
    require(len(raw)==640*480*7 and zlib.crc32(raw)==f["crc32"],"missing_original")
    raster=np.frombuffer(raw,DTYPE).reshape(480,640)
    return dict(f,**{k:raster[k] for k in DTYPE.names})


@dataclass(frozen=True)
class Region:
    key:tuple
    location:dict
    camera:dict
    points:np.ndarray
    counts:dict
    stamp:str

    @property
    def name(self):return capture_name(self.key)

    def check(self,frame,cam):
        require(frame is not None and self.key==sample_id(frame) and dict(cam)==self.camera and
                tuple(self.location["frame_key"])==self.key and self.location.get("found") and
                digest(dump(self.location).encode("utf8"))==self.stamp and not self.points.flags.writeable,
                "different_foreground")
        return self.points


def freeze(f,loc,lock):
    """One explicit snapshot. No retrieval of a previous successful location."""
    require(lock and f and loc and loc.get("found"),"missing_current_target")
    lock.check()
    p=lock.profile
    require((p.calib_id,p.epoch,p.flags|1)==(f["calib_id"],f["cfg_epoch"],f["flags"]),"profile_change")
    validate_frame(f,loc,lock.cam)
    src=original(f,f["raw"])
    verify_rows(src,loc,lock.cam)
    require(all(np.array_equal(src[k],f[k]) for k in ("left","right","disp_q","conf")),"different_raster")
    snapshot=dump(loc).encode("utf8")
    points,counts=samples(src,loc,lock.cam)
    points.setflags(write=False)
    lock.check()
    return Region(sample_id(f),json.loads(snapshot),dict(lock.cam),points,counts,digest(snapshot))


def save(session,f,p,lock):
    lock.check()
    p.check(f,lock.cam)
    fresh=freeze(f,p.location,lock)
    require(np.array_equal(p.points,fresh.points) and p.counts==fresh.counts,"changed_foreground")
    folder=session.folder/p.name
    folder.mkdir(exist_ok=False)
    source=save_sample(folder,f)
    verify_sample(folder/(source+".json"))
    with (folder/"foreground.ply").open("xb") as out:out.write(ply(fresh.points))
    data=dict(format=VERSION,source=session.source,sample=p.key,location=p.location,
              counts=fresh.counts,profile=list(lock.signature),camera=lock.cam,units="mm",
              box_fitted=False,field_verified=False,stages=sources(),
              files={a.name:digest(a.read_bytes()) for a in sorted(folder.iterdir())})
    manifest=(dump(data)+"\n").encode("utf8")
    lock.check()
    with (folder/"foreground.json").open("xb") as out:out.write(manifest)
    return dict(kind="saved_foreground",directory=p.name,frame=f["frame_id"],frame_key=p.key,
                points=len(p.points),sha256=digest(manifest))


def audit(root,action,loc,cfg,frame):
    key=sample_id(frame)
    require(tuple(action["frame_key"])==key and action["frame"]==frame["frame_id"]
             and capture_name(key)==action["directory"],"wrong_foreground_id")
    folder=root/capture_name(key)
    require(not folder.is_symlink() and folder.resolve().parent==root.resolve(),"foreground_folder")
    base=f"pair_{key[3]:08x}_{key[4]:016x}"
    names={"foreground.ply",base+".osc9",base+".json"}
    require({x.name for x in folder.iterdir()}==names|{"foreground.json"} and
            all(x.is_file() and not x.is_symlink() and x.resolve().parent==folder.resolve()
                for x in folder.iterdir()),"foreground_members")
    encoded=(folder/"foreground.json").read_bytes()
    require(digest(encoded)==action["sha256"],"foreground_manifest")
    record=json.loads(encoded)
    require(set(record)=={"format","sample","source","profile","camera","units","location","box_fitted",
             "field_verified","stages","counts","files"} and record["format"]==VERSION and
             tuple(record["sample"])==key and record["source"]==cfg["source"] and
             record["profile"]==cfg["input_hashes"] and record["camera"]==cfg["camera"] and
             record["units"]=="mm" and record["location"]==loc and record["box_fitted"] is False and
             record["field_verified"] is False and source_matches(record["stages"],loc),"foreground_profile")
    require(record["files"]=={name:digest((folder/name).read_bytes()) for name in names},"foreground_files")
    data=verify_sample(folder/(base+".json"))
    require(sample_id(data)==key and all(data[k]==v for k,v in frame.items()),"wrong_foreground_sample")
    validate_frame(data,loc,cfg["camera"])
    src=original(data,(folder/(base+".osc9")).read_bytes())
    verify_rows(src,loc,cfg["camera"])
    v,counts=samples(src,loc,cfg["camera"])
    require(len(v)==action["points"] and counts==record["counts"] and
             ply(v)==(folder/"foreground.ply").read_bytes(),"different_points")

