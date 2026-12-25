"""Simulated sensor data only. Exercise measured intake without live / private files."""
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
import field_intake as d
import field_receipts as report
import hallway_capture as cap
from test_hallway_capture import mock_frame
from dev_pixels import np,Path,json,require,store


def fails(f,*a):
    try:f(*a)
    except ValueError:return
    raise AssertionError("invalid input accepted")


def test():
    params=["dev_tune",500,"X",(20,8,10),35,40,0,"纯白盒","正常","C","32"]
    test=d.label(*params)
    require(test["dist_true_mm"]==500.,"slant distance measured from floor")
    for i,v in [(0,"junk"),(1,600),(2,"q"),(3,(7,70,10)),(4,"nan"),(5,"0"),(5,"250"),
                (6,120),(7,""),(8,"no"),(9,"../"),(10,"inf")]:
        wrong=list(params);wrong[i]=v
        fails(d.label,*wrong)
    frames=[mock_frame(i) for i in range(8)]
    y,x=np.indices((31,41))
    grid=(np.stack([x,y,x,y],-1)*256).astype("<i2").tobytes()
    maps=d.indices(grid)
    geom=SimpleNamespace(wire=SimpleNamespace(epoch=97,calib_id=7),
                         cam=dict(fx=610,fy=610,cx=321,cy=246,d_cx=0,baseline_mm=30))
    cal=dict(fit_sha256="test",train=26,heldout=6,rms=.18,baseline_mm=30.,p95_vertical_px=.31)
    stats=cap.assess(frames)
    def write(root,split):
        return d.save(root,dict(test,split=split),frames,stats,{},geom,cal,"f"*64,maps)
    with TemporaryDirectory() as tmp:
        root=Path(tmp).resolve()
        base=root/"development"
        private=root/"isolated"
        with patch.object(d,"ROOT",base):
            fails(write,base/"blind_eval","blind_eval")
            key=write(base/"dev_tune","dev_tune")
            blind=write(private/"blind_eval","blind_eval")
        for k,s in ((key,"dev_tune"),(blind,"blind_eval")):
            store(base/"counts"/(k+".json"),dict(split=s,band=500,pairs=8,verified=True))
        aggregated=d.totals(base)
        require(aggregated["blind_eval",500]==1,"private count")
        with patch.object(report,"RESULTS",root):
            rows=report.scan(base,base,geom,cal,maps)
            require(len(rows)==1 and rows[0]["dist_true_mm"]==500.,"eligible development")
            _,_,_,missing=report.publish(base/"audit",rows,cal,aggregated)
            require(missing==dict(dev_tune=[3,3,2,1],blind_eval=[3,4,3,4]),"unassigned groups")
            table=(base/"audit"/"manifest_summary.csv").read_text("utf-8-sig")
            require(blind not in table and "blind_eval" not in table,"private data in development")
            group=next((base/"dev_tune").iterdir())
            digest=report.sha(group/"meta.json")
            entry=dict(schema="field-operator-yaw.v1",meta_sha256=digest,ruler_sha256=report.sha(group/"ruler.json"),
                       split="dev_tune",original_yaw_deg=0,corrected_yaw_deg=-35,reason="operator correction",source="operator")
            patchfile=base/"corrections"/(digest+".json")
            store(patchfile,entry)
            item=report.checked_label(group,json.loads((group/"meta.json").read_bytes()),digest)
            require(item["yaw_note"]==-35 and item["correction_sha256"]==report.sha(patchfile),"correction")
            patchfile.write_text(json.dumps(dict(entry,ruler_sha256="0"*64)))
            fails(report.checked_label,group,json.loads((group/"meta.json").read_bytes()),digest)
            (group/"ruler.json").write_text("{}")
            fails(report.scan,base,base,geom,cal,maps)
        # Only this isolated test partition, created under TemporaryDirectory.
        replica=next((private/"blind_eval").iterdir())
        require(replica.name.startswith("sample_") and (replica/"sealed.json").is_file(),"private seal")
        info=json.loads((replica/"meta.json").read_bytes())
        require(info["dist_true_mm"] is None and info["ruler_gt_mm"] is None and
                info["box_id"] is None and info["nominal_range_mm"] is None,"private inputs")
    print("PASS synthetic tape geometry, split separation, CRC, manifest and tamper checks")


if __name__=="__main__":test()
