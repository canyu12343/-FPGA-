"""Lock only the preview policy. No metric, blind or external data used."""
from score_q6_regions import (folder,SEEDS,STUDIES,store,OUT,stamp,np,need,sha,
    Path,sys,json,ROOT,support,tabulate,compact,records,time,grade,policies)
from train_io import get
HERE=Path(__file__).resolve().parent
KEY="pair"
ORIGINAL="signed"
def lock(cache,first):
    a=get(OUT/first)
    need(a["source"]==sha(HERE/"score_q6_regions.py") and a["version"]==support.version() and
         a["mode"]=="tune" and a["cache"]==cache and a["seeds"]==list(SEEDS[:1]) and
         a["summary"]==tabulate(a["rows"]),"wrong pilot")
    return dict(cache=cache,pilot=first,trial_hash=sha(OUT/first),decision=KEY,
          validation=list(SEEDS[1:]),frozen=support.version(),physical=False,metric=False,
          files={f:sha(HERE/f) for f in ("score_q6_regions.py","score_q6_witness.py",
                "confidence_charts_v10.py","chart_test_v10.py","cell_decision_v10.py","test_q6_regions.py")},
          intent="inspect only the original Q6/disparity, no replacement",
          exclusions=["normal_again"])
def evaluate(d):
    rows=[]
    cache=d["cache"]
    for seed,site,planes in records(cache,seeds=SEEDS[1:]):
        if site in d["exclusions"]:continue
        sel,ms=policies(*planes)
        np.testing.assert_array_equal(sel[KEY],support.select(support.observe(*planes)))
        rows.append(dict(seed=seed,case=site,ms=ms,grades=grade(site,planes[2],
            {k:sel[k] for k in ("trust",ORIGINAL,KEY)})))
    summary=tabulate(rows)
    A,B=[{k:v[name] for k,v in summary.items()} for name in (KEY,ORIGINAL)]
    p50,p90,peak=np.percentile([a["ms"] for a in rows[1:]],[50,90,100]).tolist()
    tests=dict(valid=A["valid"]["ok_pct"]>B["valid"]["ok_pct"]+3,
        mistakes=A["valid"]["err_pct"]<B["valid"]["err_pct"],
        clear=A["clear"]["ok_pct"]>=99,
        edges=A["silhouette"]["ok_pct"]>=92 and A["silhouette"]["err_pct"]<B["silhouette"]["err_pct"],
        occluded=A["occluded"]["coverage"]<=B["occluded"]["coverage"],
        null=A["negative"]["coverage"]<=.08 and A["negative"]["coverage"]<.25*B["negative"]["coverage"],
        low=A["dark"]["ok_pct"]>=70 and A["dark"]["err_pct"]<=1,
        p50=p50<=6)
    return dict(tests=tests,passed=all(tests.values()),summary=summary,rows=rows,
          ms_p50_p90_peak=[p50,p90,peak],
          sources={str(k):sha(folder(cache)/f"{k}.json") for k in SEEDS[1:]})
if __name__=="__main__":
    if sys.argv[1]=="freeze":
        f=OUT/("cell_lock_"+stamp()+".json")
        sig=store(f,lock(*sys.argv[2:]))
        print(f.name,sig)
    else:
        action,f,sig=sys.argv[1:]
        need(action=="check" and sha(OUT/f)==sig,"lock digest")
        d=get(OUT/f)
        need(d==lock(d["cache"],d["pilot"]),"changed policy")
        report=evaluate(d)
        need(d==lock(d["cache"],d["pilot"]),"stale policy")
        file=OUT/("cell_check_"+stamp()+".json")
        print(file.name,store(file,dict(report,lock=f,digest=sig)))
        compact(report["summary"])
        print(report["tests"],report["ms_p50_p90_peak"])
        if not report["passed"]:raise SystemExit(2)
