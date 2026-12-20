"""Purely synthetic session fixtures. No sockets and no persisted hardware claim."""
from test_contest_measure import scene,box_evidence,measure,sample_id,POLICY
from station_session_v9 import Session
from contest_audit_v9 import processing_evidence
from contest_record_v9 import dump
from test_station_receipts import must_fail,SIM
from pathlib import Path
from copy import deepcopy
import json,tempfile


def main():
    f,lock=scene()
    lock.signature=["fixture"]*3
    for detector in ("q6_binocular_v9.5","q6_consensus_v9.6","q6_compete_v9.8"):
        with tempfile.TemporaryDirectory(dir=SIM) as tmp:
            root=Path(tmp)
            s=Session(root,lock.profile,lock,"udp_gui",detector=detector)
            s.log.close()
            s.events.close()
            f1=root/"profile.json"
            expect=f1.read_bytes()
            cfg=json.loads(expect)
            v=processing_evidence(cfg)
            assert cfg["format"]=="OSC9-5" and v["local_sources_match"] and v["detector"]==detector
            changed=deepcopy(cfg)
            changed["processing"].pop("static_check")
            must_fail(lambda:processing_evidence(changed),"processing_motion_policy")
            changed["format"]="OSC9-4"
            from station_session_v9 import implementations
            if detector=="q6_compete_v9.8":
                must_fail(lambda:processing_evidence(changed),"unknown_location_method")
            else:
                changed["processing"]["sources"]=implementations(detector,"OSC9-4")
                assert processing_evidence(changed)["local_sources_match"]
            must_fail(lambda:Session(root,lock.profile,lock,"udp_gui",detector=detector),"require_empty_session")
            assert f1.read_bytes()==expect
            must_fail(lambda:processing_evidence(dict(cfg,format="OSC9-3")),"old_protocol")
            damaged=deepcopy(cfg)
            damaged["processing"]["library_sha256"]="bad"
            must_fail(lambda:processing_evidence(damaged),"processing_kernel")
            damaged=deepcopy(cfg)
            damaged["processing"]["sources"].pop("surface_sparse_v9")
            must_fail(lambda:processing_evidence(damaged),"processing_sources")
            cfg["processing"]["sources"]["surface_window_v9"]="0"*64
            assert not processing_evidence(cfg)["local_sources_match"]
            print("PASS",detector,"new session, kernel, source drift, old session immutability")
    r=json.loads(dump(measure([f],lock)))
    assert "dimensions_mm" in r
    def verify(o):box_evidence(o,{sample_id(f):f},POLICY,lock.cam)
    verify(r)
    for i in range(9):
        other=deepcopy(r)
        pixel=other["image_center"] if i==8 else other["corners_px"][i]
        pixel[i%2]+=1.
        must_fail(lambda:verify(other),"box_projection")
    print("PASS manual replay of 8 corners + center, independent pixel tamper tests")


if __name__=="__main__":main()

