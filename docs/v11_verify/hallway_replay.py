"""Bit-exact offline checks for local OSC9 development groups.

Rebuild each rectified eye from raw luma with the verified Q12.4 grid.
The Q6 and confidence arrays only come from the saved hardware payload.
The check covers every byte in the original seven-byte-per-pixel CRC.
"""
import zlib
import hashlib
import argparse
import re
from check_live_alignment import DTYPE,field
from hallway_capture import RESULTS,sha,np,cv2,json,Path,require,EYES,m
from hallway_audit import local,verify,excluded_empty
from live_binding import current


def weights(u,v):
    x,y=u>>4,v>>4
    i,j=u&15,v&15
    return x,y,i,j


def linear(grid,x,y,i,j):
    a=grid[y,x]*(16-i)+grid[y,x+1]*i
    b=grid[y+1,x]*(16-i)+grid[y+1,x+1]*i
    return (a*(16-j)+b*j+128)>>8


def indices(data):
    ref=np.frombuffer(data,"<i2").astype(np.int32).reshape(31,41,4)
    y,x=np.ogrid[:480,:640]
    w=weights(x.astype(np.int32),y.astype(np.int32))
    maps=[]
    for side in (0,2):
        u,v=(linear(ref[:,:,k],*w) for k in (side,side+1))
        valid=(u>=0)&(v>=0)&(u<16*639)&(v<16*479)
        maps.append((valid,weights(np.where(valid,u,0),np.where(valid,v,0))))
    return maps


def recover(group,r,maps):
    require(len(r.get("native",{}))==8,"no native data in this group")
    for i,item in enumerate(r["exposures"]):
        f=np.empty((480,640),dtype=DTYPE)
        for eye,src,dest,(valid,w) in zip("LR",EYES,("left","right"),maps,strict=True):
            blob=(group/f"{eye}_{i:02d}.png").read_bytes()
            f[src]=cv2.imdecode(np.frombuffer(blob,"u1"),cv2.IMREAD_UNCHANGED)
            f[dest]=np.where(valid,linear(f[src],*w),0)
        raw=(group/f"q6_conf_{i:02d}.bin").read_bytes()
        f["disp_q"]=np.frombuffer(raw,"<u2",307200).reshape(480,640)
        f["conf"]=np.frombuffer(raw,"u1",307200,614400).reshape(480,640)
        require(zlib.crc32(f.tobytes())==item["frame"]["crc"],"seven-byte pixel CRC mismatch")
        f.flags.writeable=False
        yield f


def groups(session):
    require(re.fullmatch(r"hallway_\d{8}_\d{6}",session),"unknown session")
    base=local(RESULTS/session)
    require(base.is_dir(),"missing session")
    binding,geom,grid=current()
    _,cal=field.manifest()
    require(hashlib.sha256(grid).hexdigest()==binding["grid"],"unbound grid")
    mapped=indices(grid)
    camera=m.camera(geom)
    for split in ("empty_ref","dev_tune"):
        branch=local(base/split)
        if not branch.is_dir():continue
        for g in sorted(branch.iterdir()):
            if not g.is_dir():continue
            entry=json.loads(local(g/"meta.json").read_bytes())
            if entry["quality"]["strict_still"] is not True:continue
            meta,hs=verify(g)
            if excluded_empty(g,meta,hs):continue
            require(meta["quality"]["strict_still"] is True,"nonstatic group")
            require(meta["expected_pair_sha256"]==cal["fit_sha256"] and
                    meta["camera"]==camera and
                    all(s["frame"]["cal"]==geom.wire.calib_id and
                        s["frame"]["epoch"]==geom.wire.epoch for s in meta["exposures"]),
                    "profile mismatch")
            if not meta.get("native"):continue
            frames=list(recover(g,meta,mapped))
            yield hs,frames,camera


if __name__=="__main__":
    cmd=argparse.ArgumentParser(description=__doc__)
    cmd.add_argument("session")
    total=0
    for key,frames,_ in groups(cmd.parse_args().session):
        print(key[:12],len(frames),"original CRCs matched",flush=True)
        total+=len(frames)
    require(total>0,"no native records")
    print("verified native stereo observations",total)
