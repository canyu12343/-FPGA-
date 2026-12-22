"""Exercise field persistence with generated data in an isolated temporary directory."""
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
from check_live_alignment import DTYPE
import hallway_capture as c
import hallway_audit as audit
import hallway_replay as replay
import zlib
from hallway_capture import np,cv2,Path,json,require,sha


def mock_frame(i):
    f=np.zeros((480,640),dtype=DTYPE)
    f["disp_q"][:]=4700+i
    f["conf"][:]=249-i
    f["raw_left"]=100
    f["raw_right"]=120
    f["raw_left"][40:90,10:80]=80+i
    f["raw_right"][150:180,410:480]=75-i
    for dest,src in zip(("left","right"),c.EYES):
        f[dest][:-1,:-1]=f[src][:-1,:-1]
    return dict(frame=dict(id=i,tick=str(900000*i),cal=7,epoch=97,generation=3,crc=zlib.crc32(f.tobytes())),
                rx_generation=3,dt=.145,age_ms=1.,trusted=64.,invalid=12.),f


def test():
    frames=[mock_frame(i) for i in range(8)]
    a,b=[p[0] for p in frames[:2]]
    require(c.linked(a,b),"normal")
    for bad in [dict(rx_generation=5),*(dict(frame=dict(b["frame"],**diff)) for diff in
            [dict(id=3),dict(generation=4),dict(cal=2),dict(epoch=1),dict(tick="12")])]:
        require(not c.linked(a,dict(b,**bad)),"ignored discontinuity")
    require(c.linked(dict(a,frame=dict(a["frame"],id=4294967295)),
                     dict(b,frame=dict(b["frame"],id=0))),"wrap")
    require(not c.assess(frames)["issue"],"simulated group")
    f=mock_frame(7)
    f[1]["raw_right"][:]=28
    require(c.assess(frames[:-1]+[f])["issue"]=="not_static","motion in right eye")
    # A small moving patch is almost invisible to a global mean check.
    event=mock_frame(0)
    event[1]["raw_left"][10:30,360:378]=255
    samples=[event]+frames[1:]
    v=c.assess(samples)
    require(v["motion_diff"]<=2.5 and not v["strict_still"],"local movement")
    end=mock_frame(8)
    with patch.object(c,"receive",side_effect=[(dict(a,key=str(a["frame"]["id"])),b)
                                    for a,b in samples+[end]]):
        chosen,quality,count=c.acquire(None,3.)
        require(count["local_motion"]==1 and chosen[0][0]["frame"]["id"]==1 and
                quality["strict_still"],"motion should advance the window")
    for bad in ["../S","D:\\","../blind_eval"]:
        try:c.names(bad,"S",1000,0)
        except ValueError:continue
        raise ValueError("unsafe destination")
    with TemporaryDirectory() as tmp:
        r=Path(tmp).resolve()
        src=r/"simulated.json"
        src.write_text("{}")
        with (patch.object(c,"RESULTS",r),patch.object(c,"ACTIVE",src),
              patch.object(c,"profile",return_value=(SimpleNamespace(),dict(fit_sha256="test"))),
              patch.object(c.m,"camera",return_value={"synthetic":True}),
              patch.object(c,"acquire",return_value=(frames,c.assess(frames),{}))):
            opts=("hallway_20010101_010101","near","empty",0,None)
            require(c.run(*opts,False,3)["saved_pairs"]==0 and not (r/opts[0]).exists(),"dry run")
            try:c.run(*opts,True,3,native=True,before_save=lambda data,cam:False)
            except ValueError as err:require("reference check" in str(err),"wrong guard rejection")
            else:raise AssertionError("rejected reference was saved")
            require(not (r/opts[0]).exists(),"guard wrote files before acceptance")
            c.run(*opts,True,3,native=True,before_save=lambda data,cam:len(data)==8 and cam["synthetic"])
            p,=(r/opts[0]/"empty_ref").iterdir()
            meta=json.loads((p/"meta.json").read_bytes())
            with patch.object(audit,"RESULTS",r):require(audit.audit(opts[0])==1,"audit failed")
            digest=sha(p/"meta.json")
            exc=p.parent.parent/"exclusions"/(digest+".json")
            exc.parent.mkdir()
            exc.write_text(json.dumps(dict(schema="empty-reference-exclusion.v1",split="empty_ref",
                      meta_sha256=digest,recorded_frames=meta["source_ids"],reason="object_still_visible",
                      compared_dev_sha256="3"*64)),encoding="utf8")
            with patch.object(audit,"RESULTS",r):require(audit.audit(opts[0])==0,"occupied reference counted")
            require(audit.excluded_empty(p,meta,digest),"missing exclusion")
            try:audit.excluded_empty(p,dict(meta,split="dev_tune"),digest)
            except ValueError:pass
            else:raise AssertionError("a development observation was excluded")
            require(len(meta["images"])==16 and meta["source_ids"]==list(range(8)),"count")
            for i in range(8):
                data=(p/f"q6_conf_{i:02d}.bin").read_bytes()
                require(np.all(np.frombuffer(data,"<u2",307200)==4700+i) and
                   np.all(np.frombuffer(data,"u1",307200,614400)==249-i),"Q6 layout")
            for k,v in meta["images"].items():
                i=int(k[2:4])
                decoded=cv2.imdecode(np.frombuffer((p/k).read_bytes(),np.uint8),cv2.IMREAD_UNCHANGED)
                require(v==sha(p/k) and np.array_equal(decoded,frames[i][1][c.EYES[int(k[0]=="R")]]),"lossless")
            y,x=np.indices((31,41))
            maps=replay.indices((np.stack([x,y,x,y],-1)*256).astype("<i2").tobytes())
            check=list(replay.recover(p,meta,maps))
            require(len(check)==8 and all(np.array_equal(a,b[1]) for a,b in zip(check,frames)),"CRC replay")
            meta["exposures"][0]["frame"]["crc"]^=1
            try:next(replay.recover(p,meta,maps))
            except ValueError as err:require("CRC mismatch" in str(err),"wrong integrity check")
            else:raise ValueError("invalid replay accepted")
            (p/"q6_conf_05.bin").write_bytes(b"negative-test")
            try:audit.verify(p)
            except ValueError as err:require("Q6 hash" in str(err),"wrong depth check")
            else:raise ValueError("damaged Q6 accepted")
            (p/"q6_conf_05.bin").write_bytes(c.native_planes(frames[5][1]))
            (p/"L_02.png").write_bytes(b"negative-test")
            try:audit.verify(p)
            except ValueError as err:require("image hash" in str(err),"wrong check")
            else:raise ValueError("changed PNG accepted")
    print("PASS synthetic-only capture, continuity, motion, raw eye order and hashes")


if __name__=="__main__":test()
