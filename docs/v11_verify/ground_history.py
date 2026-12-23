"""Join optional floor checks to the exact previously validated development bursts."""
from collections import Counter
import zlib
import contact_history as previous
from dev_pixels import np,cv2,get,sha,require
from udp_contest_v9 import DTYPE
from geometry_v11 import dashboard
from geometry_v11.studio import ground_link

FIT,DIGEST="registered_fit_20261223_095003_830741.json 9bb4dcab6ad823a9acf384f50ba9995cb403d833cab729e4c4b599a8de47fb08".split()
REPORT,REPORT_SHA="registered_comparison_20261223_095004_371144.json 6d4b0def2be512164a2e5c0551ad4ce533cddef502cacf85935d1f4048351d0d".split()
LOCATION,LOCATION_SHA="ground_mark_20261223_095318_562296.json d0d88b59ef2beb584be1cf8cc31dfdd2b88abe04b88dba2afa7b277ce2e28377".split()


def records():
    checks=previous.fetch(FIT,DIGEST,REPORT,REPORT_SHA)
    if checks is None:return None
    predicted,scores=checks
    source=previous.base.old
    folder=source.session(source.SESSION)/"diagnostics"
    point_path=source.local(folder/LOCATION)
    require(sha(point_path)==LOCATION_SHA,"unverified ground points")
    points=get(point_path)
    require(points["development_only"] and not points["blind_opened"] and
            not points["accuracy_verified"] and scores["sources"]["prediction"]==FIT and
            scores["sources"]["prediction_sha"]==DIGEST and points["source"]["initial_sha"]==
            predicted["source"]["initial_sha"]==source.JOINT_SHA,"scope")
    models=predicted["rows"]
    comparison={r["id"]:r for r in scores["rows"]}
    require(len(comparison)==len(scores["rows"])==21 and len(models)==27 and
            len(set(k[:7] for k in models))==27 and set(points["rows"])==set(models) and
            set(comparison).issubset(models),"unexpected roster")
    rows={}
    for key,r in models.items():
        p=points["rows"][key]
        change=r["strips"]
        require(p["sensor_sha256"]==r["sensor_sha256"] and
                p["registered"]==("accepted" in r["alignment"]) and
                p["accepted"]==(p["point"] is not None) and
                ("dims" in r["review"])==("dims" in change) and
                (not change["applied"] or (p["registered"] and
                 change["evidence"]["boundaries"]>=2)),"model or location provenance")
        rows[key[:7]]=r,comparison.get(key),p
    return rows,scores["summary"]


def load():
    saved=records()
    index,packets=previous.load()
    if saved is None:return index,packets
    rows,summary=saved
    require(index["static_digest"] and len(packets)==27,"missing main review")
    index["registered_digest"]=REPORT_SHA[:12]
    index["geometry_digest"]=LOCATION_SHA[:12]
    for name in ("measured","earlier"):
        index["summary"][name]["registered"]=summary[name]["strips"]
    stats=Counter()
    for meta,payload in packets:
        item=meta["sample"]
        full,score,pt=rows.pop(item["ref"])
        mark=full["strips"]
        main=full["review"]
        require(meta["sensor_digest"]==full["sensor_sha256"][:12] and
                ("dims" in main)==bool(meta["review"]) and
                ((score is None)==(item["partition"]=="empty")),"wrong exposure")
        if "dims" in main:
            require(np.allclose(meta["review"]["corners"],main["corners"],atol=1.e-4,rtol=0.),
                    "baseline changed")
        meta["registered"]=previous.base.old.box(mark,meta["cam"])
        meta["evidence"]["registered"]=mark.get("reason","ok")
        meta["registered_check"]=dict(applied=mark["applied"],reason=mark.get("cause"),
            boundaries=mark.get("evidence",{}).get("boundaries"))
        stats["updates"]+=int(mark["applied"])
        stats["aligned"]+=int(pt["registered"] and score is not None)
        stats["points" if score is not None else "empty_points"]+=int(pt["accepted"])
        if score is not None:
            require(score["tier_mm"]==item["tier"] and score["partition"]==item["partition"],
                    "wrong development stratum")
            val=score["strips"]
            if "dims" in main:
                require(np.allclose(val["truth"],meta["compare"]["review"]["truth"]),
                        "wrong answer table")
            meta["compare"]["registered"]=val
        terminal=np.frombuffer(payload,DTYPE).reshape(480,640)
        require(zlib.crc32(payload)==meta["sensor_crc"],"different depth image")
        proof={k:v for k,v in pt.items() if k not in ("sensor_sha256","ms")}
        meta["ground"]=ground_link.attach(proof,dict(disp_q=terminal["disp_q"],conf=terminal["conf"],
                                                  crc32=meta["sensor_crc"]))
    require(not rows,"missing scenes")
    index["ground_stats"]=dict(stats)
    return index,packets


class Catalog(previous.Catalog):
    def _read(self):
        try:
            state,items=load()
            with self.lock:
                self.state,self.payload=state,items
        except Exception:
            import traceback
            traceback.print_exc()
            with self.lock:
                self.state=dict(phase="unavailable",live=False)
                self.payload=()


if __name__=="__main__":
    cv2.setNumThreads(1)
    index,packets=load()
    dashboard.encode(index)
    for m,b in packets:
        require(len(dashboard.encode(m))<=128000,"oversize report")
    print("PASS",len(packets),index["ground_stats"])
