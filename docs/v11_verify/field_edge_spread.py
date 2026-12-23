"""Compare the edge width in the two rectified views with the Q6 mask.

Only the E97 development inputs are admitted. Do not save pixels. The same
projected 3D hull anchors all four views of a particular observation.
"""
from pathlib import Path
from dev_pixels import sha, require, stamp, np, cv2, store
from field_launch import scenes, RESULTS
from geometry_v11.joint import edge_spread as steps
from geometry_v11.optics import native


def evaluate(im, poly):
    hits = []
    total = 0
    used = 0
    for a,b,m in steps.arcs(im,poly):
        n = m["good"]
        total += len(n)
        used += int(n.sum())
        if n.sum()>=4 and np.ptp(m["tangent"][n])>.20:
            hits.append(dict(a=a,b=b,count=int(n.sum()), widths=np.percentile(m["width"][n],[10,50,90]).tolist(),
                             distance=float(np.median(abs(m["displacement"][n]))),
                             contrast=float(np.median(abs(m["contrast"][n])))))
    return dict(total=total, kept=used, edges=hits,
                median=float(np.median([v["widths"][1] for v in hits])) if hits else None)


def density(poly, last):
    mask = cv2.fillConvexPoly(np.zeros(last.shape,"u1"),cv2.convexHull(np.rint(poly).astype("i4")),1)
    distance = cv2.distanceTransform(mask,cv2.DIST_L2,cv2.DIST_MASK_PRECISE)
    q = last["disp_q"]
    ok = (q>0)&(q<6144)&((last["conf"]&0x52)==0x42)
    def pair(low,high):
        here = (distance>low)&(distance<=high)
        return [int(np.sum(ok&here)),int(np.sum(here))]
    return [pair(i,j) for i,j in [(0,2),(2,5),(5,10),(10,1.e5)]]


def run():
    cv2.setNumThreads(1)
    require(native.connect(),"accelerator")
    rows = []
    for tag,raw,cam,p,score in scenes():
        m = p["review"]
        if "dims" not in m:
            rows.append(dict(tag=tag,digest=p["sensor_sha256"],state="n/a"))
            continue
        eyes = native.Evidence(raw).eyes
        pack = {"tag":tag, "digest":p["sensor_sha256"], "state":"model"}
        for i,label in enumerate(("left","right")):
            pack[label] = evaluate(raw[-1][label],m[label])
            pack[label+"_burst"] = evaluate(eyes[i],m[label])
        pack["density"] = density(np.array(m["left"]),raw[-1])
        rows.append(pack)
    active = [r for r in rows if r["state"]=="model"]
    require(len(rows)==27 and len(active)==19,"roster")
    for key in ("left","right","left_burst","right_burst"):
        vals=[a[key]["median"] for a in active if a[key]["median"] is not None]
        print(key, len(vals), np.percentile(vals,[10,50,90]).round(3),
              "profiles",sum(a[key]["kept"] for a in active),sum(a[key]["total"] for a in active))
    den = np.sum([a["density"] for a in active],0)
    print("Q6 strong from edge inward",den.tolist(),(den[:,0]/den[:,1]).round(4))
    out=RESULTS/("edge_study_"+stamp()+".json")
    require(out.resolve()==out and not out.exists(),"output")
    store(out, dict(development_only=True, accuracy_verified=False, epoch=97, rows=rows,
                    reader=sha(Path(__file__)), algorithm=sha(Path(steps.__file__))))
    print(out.name,sha(out))


if __name__=="__main__":
    run()
