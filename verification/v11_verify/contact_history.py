"""Bind paired wall / local ground observations and repeated measurements to exact exposures."""
from collections import Counter
from itertools import combinations
import numpy as np
import review_history as base
from dev_pixels import require,get,sha

FIT,DIGEST="contact_fit_20261223_063445_189567.json 82c41abe0ee0f6ec7b61117684a7304a080287d082251576279ca9bf7c31cac0".split()
SCORES,CHECKSUM="contact_comparison_20261223_063445_903844.json 027c8815d34c5db7dcdf092d77528e54822f630a22029d727a8c2b6578bbc1f4".split()
TRIPLES,TRIPLE_SHA="triple_fit_20261223_063446_526826.json 1a880e1a20afae40c26ee2822bd624701cb5cac7b6867c586095b869f75aed54".split()
STATS,STATS_SHA="triple_results_20261223_063447_112283.json 0c7518bc42117ffe58444a9bac69bcf21415770865c9f63994732fe7458ab6a0".split()


def fetch(prefix,raw_sha,report,score_sha):
    root=base.old.session(base.old.SESSION)/"diagnostics"
    a,b=(base.old.local(root/s) for s in (prefix,report))
    if not a.exists() and not b.exists():return None
    require(sha(a)==raw_sha and sha(b)==score_sha,"development digest")
    y,z=get(a),get(b)
    for u in (y,z):
        require(u["development_only"] and not u["blind_opened"] and
                not u["accuracy_verified"],"unapproved source")
    return y,z


def records(prior=None):
    data=fetch(FIT,DIGEST,SCORES,CHECKSUM)
    if data is None:return None
    if prior is None:prior=base.records()
    require(prior,"missing six-plane measurements")
    a,b=data
    require(a["source"]["initial_sha"]==base.old.JOINT_SHA and
            b["sources"]["prediction"]==FIT and b["sources"]["prediction_sha"]==DIGEST,
            "unknown starting point")
    index={r["id"]:r for r in b["rows"]}
    verified={}
    for k,r in a["rows"].items():
        ident=k[:7]
        x,y=prior[1][ident]
        v=index.get(k)
        require(ident not in verified and x["sensor_sha256"]==r["sensor_sha256"] and
                ((y is None)==(v is None)),"identity mismatch")
        model=x["review"]
        valid="dims" in model
        require(all(("dims" in r[m])==valid for m in ("review","walls","support")),"changed denominator")
        if valid:
            require(np.allclose(r["review"]["corners"],model["corners"],atol=1e-4,rtol=0.) and
                    np.allclose(y["review"]["truth"],v["review"]["truth"]) and
                    all(np.allclose(v[name]["truth"],v["review"]["truth"]) for name in ("walls","support")),
                    "geometry mismatch")
        if v is not None:
            require(v["partition"]==y["partition"] and v["tier_mm"]==y["tier_mm"],"group")
        verified[ident]=r,v
    require(len(verified)==27 and set(verified)==set(prior[1]) and len(index)==len(b["rows"])==21,
            "unexpected development roster")
    return b["summary"],verified


def method(candidate):
    if "dims" not in candidate:return "none"
    if "angle_fit" in candidate:return "two_walls"
    if "height_adjustment_mm" in candidate:return "contact"
    return "review"


def repeats(order,single):
    """Index examples only after checking every predicted set against its sealed score."""
    data=fetch(TRIPLES,TRIPLE_SHA,STATS,STATS_SHA)
    require(data and len(order)==len(single)==27,"triplet input")
    predicted,scored=data
    require(predicted["base"]==base.DIGEST and scored["digest"]==TRIPLE_SHA,"wrong prediction")
    sequence={k:n for n,k in enumerate(order)}
    require([s["n"] for s in single]==list(range(27)),"wrong sequence")
    # Identities used for the accounting below must never reach Measurement.compare.
    pairs=Counter()
    accepted=[]
    views={}
    for keys,item in zip(combinations(sorted(order),3),predicted["items"],strict=True):
        require(item["keys"]==list(keys),"set of exposures")
        i=sorted(sequence[k] for k in keys)
        code=".".join(map(str,i))
        d=[single[t] for t in i]
        reason=item["reason"] or "accepted"
        pairs[reason]+=1
        require((reason=="missing_model")==any(not r["review"] for r in d) and
                (reason=="accepted")==item["ok"],"presence")
        if reason=="missing_model":continue
        spread=np.array([r["review"]["dims"] for r in d])
        require(np.allclose(np.ptp(spread,axis=0)/spread.min(0)*100.,item["span_pct"]),"inconsistent spans")
        views[code]=dict(state=reason,angle=item["angle_deg"],ratio=item["ratio"],spread=item["span_pct"])
        if item["ok"]:
            mid=np.median(spread,axis=0)
            require(np.allclose(mid,item["median_mm"]) and
                    np.isclose(np.prod(mid)/1000.,item["median_volume_cm3"]),"triplet summary")
            y=np.array([np.divide(r["review"]["dims"],1.+np.array(r["review"]["error"][:3])*.01)
                        for r in d])
            require(np.allclose(y,y[0],atol=.01),"mixed references")
            target=mid/y[0]
            views[code].update(mm=mid.tolist(),volume=item["median_volume_cm3"],
                               err=((np.r_[target,np.prod(target)]-1.)*100.).tolist())
            accepted.append(i)
    tally=scored["details"]
    require(pairs==sum((Counter(v) for v in tally.values()),Counter()) and
            all(not tally[t].get("accepted") for t in ("other","empty")) and
            len(accepted)==scored["statistics"]["triplet"]["n"],"counts")
    return dict(lookup=views,examples=sorted(accepted),counts=tally,stats=scored["statistics"],
                counts_per_object=scored["object_counts"],seal=TRIPLE_SHA,score=STATS_SHA)


def load():
    index,packets=base.load()
    data=records()
    if not data:return index,packets
    summary,rows=data
    index["check_digest"]=CHECKSUM[:12]
    for tier in ("earlier","measured"):
        index["summary"][tier]["support"]=summary[tier]["support"]
    for meta,_ in packets:
        entry=meta["sample"]
        obj,score=rows.pop(entry["ref"])
        require(meta["sensor_digest"]==obj["sensor_sha256"][:12],"exposure mismatch")
        m=obj["support"]
        key=method(m)
        meta["contact"]=dict(applied=key in ("two_walls","contact"),kind=key,
              model=base.old.box(m,meta["cam"]),delta_mm=m.get("height_adjustment_mm"),
              reason=m.get("unchanged",""))
        if score:
            val=score["support"]
            meta["compare"]["support"]=val
            entry["support_pass"]=bool(val["pass_sides"])
            entry["support_worst"]=max(val["rel_pct"][:3]) if "rel_pct" in val else None
    require(not rows,"missing scenario")
    return index,packets


class Catalog(base.Catalog):
    def _read(self):
        try:
            state,packets=load()
            with self.lock:
                self.state,self.payload=state,packets
        except Exception:
            import traceback
            traceback.print_exc()
            with self.lock:
                self.state=dict(phase="unavailable",live=False)
                self.payload=()


if __name__=="__main__":
    s,m=records()
    print(s["measured"]["support"]["pass_sides"],Counter(method(v["support"]) for v,_ in m.values()))
