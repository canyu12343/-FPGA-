"""Check archived v9.6 evidence and fail closed when a witness is corrupted.

Only recorded development frames. No image matching, synthetic blind, or field data.
"""
from pathlib import Path
import sys,hashlib,json,copy,collections
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
from contest_audit_v9 import surface_evidence
from surface_consensus_v9 import METHOD,challenged,valid_proof
EVIDENCE=ROOT/"verification/board_test_kit/results_v9/optical_meter_20261220_204543_448937.json"
PIN="8fd2a91a85fb38edb30d79d342d542114445038dc31a800db0a2ac2514f4f629"
SIM=ROOT/".sim_out/v9"
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    if digest(EVIDENCE)!=PIN:raise ValueError("different release")
    report=json.loads(EVIDENCE.read_bytes())
    folder=SIM/report["folder"]
    assert report["train_only"] and not report["station_changed"] and not report["field_verified"]
    assert digest(folder/"index.json")==report["index"]
    idx=json.loads((folder/"index.json").read_bytes())
    assert len(idx["files"])==len(report["rows"])==732 and report["location"]==METHOD
    view=collections.Counter()
    examined=0
    for name,item in idx["files"].items():
        k=item["key"][0]
        bank=SIM/("panel_replay_20261220_200248_416501" if k in ("nominal","offset") else
                   "panel_replay_20261220_201507_055976")
        assert digest(folder/name)==item["sha256"] and digest(bank/name)==item["prior"]
        raw=json.loads((folder/name).read_bytes())
        actual=raw["final"]
        cam=json.loads((bank/name).read_bytes())["camera"]
        if actual["found"]:
            assert raw["original"]["found"] and valid_proof(actual)
            assert challenged(actual)==("plane_check" in actual)
            assert all(actual[f]==v for f,v in raw["original"].items() if f!="ms")
        if cam["cx"]>480:continue
        r=dict(actual,detector=METHOD,capture_to_commit_ms=28.,end_to_end_ms=None,
               last_packet_to_result_ms=100.)  # format test, never a latency claim
        def verify(data,refuse=False):
            nonlocal examined
            try:surface_evidence(data,cam,dict(commit_ms=28.))
            except ValueError:
                if refuse:
                    examined+=1
                    return
                raise
            if refuse:raise AssertionError("bad evidence accepted: "+name)
        verify(r)
        view["vga"]+=1
        if not actual["found"]:
            view["vetoed"]+=int(raw["original"]["found"])
            verify(dict(r,u=1.),True)
            verify(dict(r,plane_check={}),True)
            continue
        verify(dict(r,last_packet_to_result_ms=301.),True)
        verify(dict(r,plane_d=r["plane_d"]+1.),True)
        if "plane_check" not in actual:
            verify(dict(r,plane_check={}),True)
            continue
        view["confirmed"]+=1
        q=r.copy()
        q.pop("plane_check")
        verify(q,True)
        verify(dict(r,detector="q6_binocular_v9.5"),True)
        for field,value in (("sd",1.),("delta",-1.),("filter_sigma_px",2.),("raw_count",0),
                            ("one_sided_alpha",.16),("sigma",0.)):
            q=copy.deepcopy(r)
            q["plane_check"][field]=value
            verify(q,True)
        for side in ("whole","ring"):
            for field,value in (("vertical",1.),("dx",0.9),("effective",2.),("rho",0.),("noise",0.),("n",2)):
                q=copy.deepcopy(r)
                q["plane_check"][side][field]=value
                verify(q,True)
    assert view["vga"]>=500 and view["confirmed"]>=2 and view["vetoed"]>=5 and examined>1000
    print("PASS consensus evidence",dict(view),"mutations",examined)


if __name__=="__main__":main()

