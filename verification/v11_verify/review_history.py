"""Bind the optional six-plane comparison to a previously sealed development ledger."""
from pathlib import Path
import studio_history as old
from dev_pixels import sha,get,require

FIT,DIGEST="six_planes_fit_20261223_045740_525189.json 34ef8e37e677b0f2b93c10bc0642b24852e812c5ad3552486d1ac785fdcb3e3b".split()
SCORES,CHECKSUM="six_planes_comparison_20261223_045740_996608.json 947bf0181b50b8be4c5c886314b5350366f24046c519dd2b75e0200051f2ebc0".split()


def records():
    base=old.session(old.SESSION)/"diagnostics"
    p,s=(old.local(base/f) for f in (FIT,SCORES))
    if not p.exists() and not s.exists():
        return None
    require(sha(p)==DIGEST and sha(s)==CHECKSUM,"static review digest")
    predicted,report=get(p),get(s)
    require(report["sources"]["prediction_sha"]==DIGEST and
            report["sources"]["prediction"]==FIT and
            predicted["source"]["initial_sha"]==old.JOINT_SHA and
            all(r["development_only"] and not r["blind_opened"] and
                not r["accuracy_verified"] for r in [predicted,report]),"review role")
    key=old.local(base/old.JOINT_PRED)
    require(sha(key)==old.JOINT_SHA,"source")
    primary=get(key)["rows"]
    by_key=predicted["rows"]
    scored={r["id"]:r for r in report["rows"]}
    require(len(by_key)==27 and set(by_key)==set(primary) and len(scored)==21 and
            set(scored).issubset(primary) and len({k[:7] for k in primary})==27 and
            all(by_key[k]["sensor_sha256"]==v["sensor_sha256"] and
                by_key[k]["initial"]==v["unassisted"] for k,v in primary.items()),"ledger mismatch")
    return report["summary"],{k[:7]:(data,scored.get(k)) for k,data in by_key.items()}


def load():
    saved=records()
    index,packets=old.load()
    if saved is None:
        return index,packets
    summary,rows=saved
    for phase in ("earlier","measured"):
        index["summary"][phase]["review"]=summary[phase]["review"]
    index["static_digest"]=CHECKSUM[:12]
    for n,(meta,raw) in enumerate(packets):
        entry=meta["sample"]
        d,results=rows.pop(entry["ref"])
        require(entry["index"]==n and index["items"][n]==entry and
                meta["sensor_digest"]==d["sensor_sha256"][:12] and
                (entry["partition"]=="empty")== (results is None),"exposure mismatch")
        update=d["review"]
        meta["review"]=old.box(update,meta["cam"])
        meta["evidence"]["review"]=update.get("reason","ok")
        meta["boundary"]=update.get("review")
        if results:
            require(results["partition"]==entry["partition"] and results["tier_mm"]==entry["tier"],
                    "wrong stratum")
            check=results["review"]
            meta["compare"]["review"]=check
            entry["review_pass"]=bool(check["pass_sides"])
            entry["review_worst"]=max(check["rel_pct"][:3]) if "rel_pct" in check else None
    require(not rows,"not all review scenes used")
    return index,packets


class Catalog(old.Catalog):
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
    from geometry_v11.dashboard import encode
    index,packets=load()
    encode(index)
    for data,_ in packets:
        encode(data)
    print("ledger",len(packets),index.get("static_digest"),
          sum(meta.get("review") is not None for meta,_ in packets),
          sum(int(item.get("review_pass",False)) for item in index["items"]))
