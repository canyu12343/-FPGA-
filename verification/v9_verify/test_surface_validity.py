"""Evidence invariants and mutation tests. Does not run or tune the locator."""
import json,sys,hashlib,copy
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
from contest_audit_v9 import surface_evidence
from surface_sparse_v9 import METHOD
from collections import Counter
EVIDENCE=ROOT/"verification/board_test_kit/results_v9/surface_surface_sparse_v9_20261220_194253_632609.json"
PIN="393dda37dde23ca16d21e3356895136e32d6b0223a88117b1002c1b5c83cf2f7"


def run():
    raw=EVIDENCE.read_bytes()
    assert hashlib.sha256(raw).hexdigest()==PIN
    seen=Counter()
    mutations=0
    bank=json.loads(raw)
    for t in bank["rows"]:
        pred=t["new"]["prediction"]
        assert pred["found"]==t["new"]["scores"]["found"]
        if t["scope"]=="transfer":
            cam=dict(fx=620.52,fy=618.2,cx=318.15,cy=240.8,baseline_mm=30.397,d_cx=-.21)
        elif t["group"] in ("white","carton"):
            plan=json.loads((ROOT/".sim_out/v9/pose_train/pack01/design.json").read_bytes())
            cam=plan["training"][t["index"]]["cam"]
        elif t["group"]=="far_vga":
            f=ROOT/".sim_out/v9/far_vga_train_20261220_172319_888415/manifest.json"
            cam=json.loads(f.read_bytes())["rows"][t["index"]]["cam"]
        else:
            f=ROOT/".sim_out/v9/optical_train"/t["group"]/"cases.json"
            packed=json.loads(f.read_bytes())
            cam=packed["rows"][t["index"]]["cam"]
        if cam["cx"]>480:continue  # OSC9 station receipts are VGA only.
        r=dict(pred,detector=METHOD,capture_to_commit_ms=28.,end_to_end_ms=None,
               last_packet_to_result_ms=100.)  # synthetic receipt envelope, no latency claim
        def replay(data,expect_error=False):
            try:surface_evidence(data,cam,dict(commit_ms=28.))
            except ValueError:
                if expect_error:return
                raise
            if expect_error:raise AssertionError("altered optical proof accepted")
        replay(r)
        seen[pred.get("evidence","refused")]+=1
        if not pred["found"]:
            replay(dict(r,xyz_mm=[1,2,3]),True)
            mutations+=1
            continue
        for corrupted in (dict(r,u=r["u"]+2),dict(r,plane_d=r["plane_d"]+4),
                          dict(r,last_packet_to_result_ms=399.),dict(r,evidence="unknown")):
            replay(corrupted,True)
            mutations+=1
        for key,field in (("optical","effect_px"),("phase","delta"),("match","avg")):
            if key in r:
                q=copy.deepcopy(r)
                q[key][field]+=1.5
                replay(q,True)
                mutations+=1
    assert len(seen)>=5 and mutations>800
    print("PASS current-frame projections and optical proofs",dict(seen),"rejected mutations",mutations)


if __name__=="__main__":run()
