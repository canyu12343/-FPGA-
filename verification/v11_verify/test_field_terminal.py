"""Development-only replay contract. Synthetic cases, no live sockets or parcel files."""
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import io
import field_terminal_predict as pred
import field_terminal_score as scor
from dev_pixels import require,store,get,sha


def refuse(f):
    try:f()
    except ValueError:return
    raise AssertionError("invalid evidence accepted")


def test():
    row=dict(dist_tier_mm=500,L_mm=200,W_mm=100,H_mm=50,dist_true_mm=500)
    proposal=dict(dims=[200,100,50],rig_range_mm=500,volume_cm3=1000)
    require(scor.metric(row,proposal)["pass_all"],"units")
    for bad in (dict(dims=[204,100,50]),dict(rig_range_mm=510),dict(volume_cm3=960)):
        require(not scor.metric(row,dict(proposal,**bad))["pass_all"],"failed metric excluded")
    refuse(lambda:scor.metric(row,dict(proposal,rig_range_mm=float("inf"))))
    with TemporaryDirectory() as tmp:
        base=Path(tmp).resolve()
        folder="hallway_20000101_000000"
        audit="20000101_000001_123456"
        root=base/"audit"/audit
        root.mkdir(parents=True)
        table=root/"manifest_summary.csv"
        table.write_text("split,meta_sha256,box_id,yaw_deg_note,dist_tier_mm,L_mm,W_mm,H_mm,dist_true_mm\n"
                         "dev_tune,test1,X,0,500,200,100,50,500\n"
                         "empty_ref,test2,,,,,,,\n",encoding="utf-8-sig")
        store(root/"index.json",dict(manifest=sha(table),verified_development=1,
                                     blind_opened=False,measured_only=True))
        rejected=dict(reason="no_evidence")
        dev=dict(strongest=rejected,physical=proposal,triplet=rejected)
        empty=dict(strongest=proposal,physical=rejected,triplet=rejected)
        with patch.object(pred,"session",return_value=base),patch.object(scor,"session",return_value=base),\
             patch.object(pred,"groups",return_value=[("test1",None,None),("test2",None,None)]),\
             patch.object(pred,"compare",side_effect=[dev,empty]),redirect_stdout(io.StringIO()):
            pred.predict(folder)
            output,=[f for f in (base/"diagnostics").glob("terminals_*.json")
                      if not f.name.endswith(".seal.json")]
            def check():scor.score(folder,output.name,audit)
            check()
            f,=(base/"diagnostics").glob("terminal_score_*.json")
            score=get(f)
            require(score["measured_groups"]==score["empty_groups"]==1,"denominators")
            counts=score["counts"]
            require(counts["physical"]["pass_all"]==1 and counts["strongest"]["false_alarms"]==1
                    and counts["triplet"]["pass_all"]==0,"counting")
            before=output.read_bytes()
            output.write_bytes(before+b" ")
            refuse(check)
            output.write_bytes(before)
            table.write_bytes(table.read_bytes()+b" ")
            refuse(check)
    print("PASS separate labels, rejected cases, empty false positives and changed evidence")


if __name__=="__main__":test()
