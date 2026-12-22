"""Exercise field persistence with generated data in an isolated temporary directory."""
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
from check_live_alignment import DTYPE
import hallway_capture as c
import hallway_audit as audit
from hallway_capture import np,cv2,Path,json,require,sha


def mock_frame(i):
    f=np.zeros((480,640),dtype=DTYPE)
    f["raw_left"]=100
    f["raw_right"]=120
    f["raw_left"][40:90,10:80]=80+i
    f["raw_right"][150:180,410:480]=75-i
    return dict(frame=dict(id=i,tick=str(900000*i),cal=7,epoch=97,generation=3,crc=i+91),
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
            c.run(*opts,True,3)
            p,=(r/opts[0]/"empty_ref").iterdir()
            meta=json.loads((p/"meta.json").read_bytes())
            with patch.object(audit,"RESULTS",r):require(audit.audit(opts[0])==1,"audit failed")
            require(len(meta["images"])==16 and meta["source_ids"]==list(range(8)),"count")
            for k,v in meta["images"].items():
                i=int(k[2:4])
                decoded=cv2.imdecode(np.frombuffer((p/k).read_bytes(),np.uint8),cv2.IMREAD_UNCHANGED)
                require(v==sha(p/k) and np.array_equal(decoded,frames[i][1][c.EYES[int(k[0]=="R")]]),"lossless")
            (p/"L_02.png").write_bytes(b"negative-test")
            try:audit.verify(p)
            except ValueError as err:require("image hash" in str(err),"wrong check")
            else:raise ValueError("changed PNG accepted")
    print("PASS synthetic-only capture, continuity, motion, raw eye order and hashes")


if __name__=="__main__":test()
