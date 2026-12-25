"""Only aggregate numeric diagnostics leave the local development archive."""
from dev_pixels import WORK,Path,get,sha,store,require,sys,np
from evaluation_reference import LEVELS
from contest_score import scores
from admission_score import iou

def test():
    from contest_score import metric,stats
    ref=dict(group="vga",i=0,identity="A",has=True,z=1000,label=["test"],approx_h_px=20.,
             dims=[100,50,80],true_B=30.,center=[15,0,1000])
    row=dict(source="A",group="vga",i=0,camera={"baseline_mm":30.})
    exact=metric(dict(row,dims=[50,100,80],center=ref["center"]),ref)
    oversized=metric(dict(row,dims=[101,50.5,80],center=[15,0,1030]),ref)
    missed=metric(row,ref)
    false=metric(dict(row,dims=[50,100,80]),dict(ref,has=False))
    measured=stats([exact,oversized,missed,false])
    require(exact["size_d"] and exact["size_z"] and exact["vol_ok"] and
            oversized["size_ok"] and not oversized["size_d"] and not oversized["vol_ok"],"separate objectives")
    require(measured["positive"]==3 and measured["LWH"]==2 and measured["LWH_D"]==1 and
            measured["negative_outputs"]==1 and measured["rejected"]==1,"refusals and false positives")
    require(iou(None,[0,0,5,5])==0 and iou([0,0,3,3],[0,0,1,3])==.5,"closed pixel bounds")
    try:metric(dict(row,source="B"),ref)
    except ValueError:pass
    else:raise AssertionError("different image accepted")

def summarize(tag):
    a=WORK/tag/"score.json"
    b=WORK/tag/"admission_score.json"
    metrics=get(a)
    gates=get(b)
    require(all(d["train_only"] and not d["physical"] for d in [metrics,gates]) and
            gates["predictions"]==sha(a),"inconsistent scope")
    require(metrics["sources"]["contest_score.py"]==sha(Path(__file__).with_name("contest_score.py")) and
            gates["scorer"]==sha(Path(__file__).with_name("admission_score.py")),"changed scoring")
    fields="""positive negative negative_outputs fits rejected LWH LWH_D LWH_Z LWHV over10
        axis_failures max_dimension_pct abs_axes_pct XYZ_mm axial_mm range_mm range_pct
        cost_ms pairs pair_LWH pair_LWH_D""".split()
    selected={}
    for name,groups in metrics["summary"].items():
        for group,summary in groups.items():
            selected.setdefault(name,{})[group]={k:{f:r[f] for f in fields if f in r}
                for k,r in summary.items() if k in {"all","500","1000","2000","3000","h0","h5","h10","h20"}}
    package=dict(scope="Synthetic TRAIN only. No accuracy claim for physical objects.",train_only=True,
        hardware="rtl = synthetic stereo passed through the 720p RTL; vga = development Q6 archive",
        physical=False,percentiles=[50,90,95,100],axes=["L","W","H","V"],
        level_pct=LEVELS,checksums=dict(scores=sha(a),components=sha(b),reference=metrics["sources"]["dev_reference.json"]),
        estimates=selected,components=gates["groups"])
    target=Path(__file__).with_name("dev_summary.json")
    print("summary",store(target,package,True))
if __name__=="__main__":
    test()
    if len(sys.argv)==2 and sys.argv[1]=="--test":print("PASS scoring denominators, orientation, volume, range, input identity and ROI")
    elif len(sys.argv)==2 and sys.argv[1].isalnum():summarize(sys.argv[1])
    else:raise SystemExit("supply --test or an alphanumeric tag")
