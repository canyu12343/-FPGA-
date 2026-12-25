"""Same-frame colour quantisation and spatial coverage on the certified dev roll.

Error here means only the loss from rendering a Q6 record as a colour.
No raw or rectified image is written. No reference distances or dimensions.
"""
from pathlib import Path
import zlib
import numpy as np
import review_history
import udp_contest_v9 as wire
import detail_cells as view
from dev_pixels import cv2,require,stamp,sha,store

RUN=Path(__file__).resolve().parents[2]/".sim_out/v11"


def count(frame,roi,v,d):
    raw=view.native(frame)
    n=int(roi.sum())
    both=raw & roi & v
    e=np.abs(d[both]-frame["disp_q"][both])/64.
    return dict(total=n,eligible=int(np.count_nonzero(raw&roi)),seen=int(np.count_nonzero(v&roi)),
                matched=int(both.sum()),spilled=int(np.count_nonzero(roi&v&~raw)),
                error_px=float(e.sum()))


def collect():
    idx,source=review_history.load()
    require(not idx["live"] and len(source)==27,"development only")
    rows=[]
    for i,(meta,raw) in enumerate(source):
        require(meta["origin"]=="development" and not meta["live"] and
                zlib.crc32(raw)==meta["sensor_crc"] and meta["sample"]["index"]==i,
                "wrong frame identity")
        frame=np.frombuffer(raw,wire.DTYPE).reshape(480,640)
        # Compare the same pixels in each display. The fitted model only
        # specifies where to report a second, descriptive edge statistic.
        regions={"full":np.ones((480,640),bool)}
        if meta["review"]:
            m=np.zeros((480,640),np.uint8)
            p=np.rint(meta["review"]["left"]).astype(np.int32)
            cv2.fillConvexPoly(m,cv2.convexHull(p),1)
            inside=cv2.erode(m,np.ones((7,7),np.uint8))>0
            regions.update(inner=inside,band=(m>0)&~inside)
        prev=view.reduce_pixels(frame)
        p0,d0=view.layers(prev,True)
        variants={"v16":(p0,d0)}
        for limit,minimum in ((16,2),(32,2),(64,2),(32,3)):
            now=view.cells(frame,limit,minimum)
            mask,d=view.layers(now)
            require(np.array_equal(now&15,prev&15) and not (mask & ~view.native(frame)).any(),
                    "changed luma or false colour")
            variants[f"q{limit}_min{minimum}"]=mask,d
        for name,(v,d) in variants.items():
            for region,roi in regions.items():
                row=count(frame,roi,v,d)
                shared=roi & v & p0 & view.native(frame)
                row["shared"]=int(shared.sum())
                row["previous_error"]=float(np.abs(frame["disp_q"][shared]-d0[shared]).sum()/64.)
                row["new_error"]=float(np.abs(frame["disp_q"][shared]-d[shared]).sum()/64.)
                rows.append(dict(row,n=i+1,region=region,mode=name))
    return rows


def statistics(rows):
    out={}
    for scope in ("full","inner","band"):
        for mode in dict.fromkeys(r["mode"] for r in rows):
            sub=[r for r in rows if r["mode"]==mode and r["region"]==scope]
            def total(key):return sum(row[key] for row in sub)
            require(len(sub)==(27 if scope=="full" else 19) and total("shared")>0,"denominator")
            require(total("seen")==total("matched")+total("spilled"),"partition")
            out[scope+"_"+mode]=dict(samples=len(sub),native=total("eligible"),displayed=total("seen"),
                retained_pct=round(100*total("matched")/total("eligible"),4),false_positions=total("spilled"),
                error_px=round(total("error_px")/total("matched"),6),shared=total("shared"),
                previous=round(total("previous_error")/total("shared"),6),
                current=round(total("new_error")/total("shared"),6))
    return out


if __name__=="__main__":
    cv2.setNumThreads(1)
    rows=collect()
    result=statistics(rows)
    for k,t in result.items():
        print(k,t["retained_pct"],t["false_positions"],t["error_px"],t["previous"],t["current"])
    name=RUN/("display_detail_"+stamp()+".json")
    require(name.resolve()==name and not name.exists(),"result path")
    store(name,dict(archive=review_history.DIGEST,script=sha(Path(__file__)),model=sha(Path(view.__file__)),
                    evaluation="display_Q6_only",development=True,results=result,rows=rows))
    print("PASS",name.name,sha(name))
