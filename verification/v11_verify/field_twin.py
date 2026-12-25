"""Generate the local, read-only corridor measurement viewer.

No images, names, capture metadata, or instructions to contact any device are
included. The HTML contains private *derived depth data* and is local only.
Only the pre-authorised E97 development roll, never any blind exposure.
"""
import base64
import hashlib
import json
from pathlib import Path
import tempfile
import zlib

import numpy as np

import review_history
import detail_cells as candidate
import udp_contest_v9 as wire
from panel_wire_scan import reduce_pixels
from field_depth_support import observations
from panel_art import HEAT
from dev_pixels import require

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
UI = ROOT/".sim_out/v11/display_ui"
DEST = UI/"PG200_corridor_3D.html"
METRICS = ("dims", "volume_cm3", "rig_range_mm", "corners", "left", "xyz")
LIMITS = {500:1., 1000:1.5, 2000:2., 3000:3.}


def packed(a):
    raw = np.ascontiguousarray(a).tobytes()
    blob = zlib.compress(raw, 6)
    require(zlib.decompress(blob) == raw, "deflate")
    return dict(z=base64.b64encode(blob).decode("ascii"), crc=zlib.crc32(raw), length=len(raw))


def numbers(xs, digits=6):
    x = np.asarray(xs, np.float64)
    require(np.isfinite(x).all(), "numeric input")
    return x.round(digits).tolist()


def box(meta):
    fit = meta["review"]
    entry = meta["sample"]
    if fit is None:
        require(meta["evidence"]["review"] == "missing_views" and
                entry["partition"] in ("empty","earlier"),"different refusal")
        return None
    require(fit["accuracy_verified"] is False and fit["hidden_inferred"] and
            entry["partition"] != "empty", "unexpected published model")
    result = {k:numbers(fit[k]) for k in METRICS}
    sides = np.asarray(fit["dims"],float)
    corners = np.asarray(fit["corners"],float)
    require(corners.shape == (8,3) and np.allclose(corners.mean(0),fit["xyz"]) and
            np.allclose(np.sort(np.linalg.norm(corners[[1,2,4]]-corners[0],axis=1)),np.sort(sides)),
            "inconsistent wireframe")
    axis=corners[1]-corners[0]
    require(np.isclose(np.linalg.norm(axis),sides[2]) and abs(axis[1])>.5*sides[2],
            "no reliable height axis")
    # The same frozen measurements have already been scored in a separate step.
    # Only the readout uses that table. Geometry, colour and framing never do.
    score = meta["compare"]["review"]
    size = 5 if entry["partition"] == "measured" else 4
    est = [*fit["dims"], fit["volume_cm3"], fit["rig_range_mm"]]
    require(np.allclose(est[:size],score["estimate"]) and
            np.isclose(sides.prod()*.001,est[3]),"model to score mismatch")
    ref = np.asarray(score["truth"],float)
    err = np.abs(np.asarray(est[:size])/ref-1)*100
    gate = LIMITS[entry["tier"]]
    require(len(ref)==size and (ref>0).all() and np.allclose(err,score["rel_pct"]) and
            score["pass_sides"]==bool(max(err[:3]) < gate),"incorrect archive score")
    if size==5:
        require(bool(max(err)<gate)==score["pass_all"] and score["limit_pct"]==gate,"all five")
    result.update(ref=numbers(ref),err=numbers(err),gate=gate,passed=bool(score["pass_sides"]),
                  five=bool(score["pass_all"]) if size==5 else None)
    return result


def check_surfaces(fit, q, intrinsics):
    """Independent contour agreement check. Never fill a missing disparity."""
    if not fit:
        return None
    fx,fy,cx,cy,B,dc = intrinsics
    corners = np.asarray(fit["corners"])
    inv = np.linalg.inv(corners[[1,2,4]]-corners[0])
    p = corners[0]@inv
    v,u = np.indices(q.shape)
    rays = np.stack(((u-cx)/fx,(v-cy)/fy,np.ones_like(v)),2)@inv
    with np.errstate(divide="ignore",invalid="ignore"):
        a = p/rays
        b = (p+1.)/rays
    near = np.minimum(a,b).max(2)
    far = np.maximum(a,b).min(2)
    hit = (near>0)&(near<=far)
    discrepancy = q/64.-(fx*B/np.where(hit,near,1.)+dc)
    mark = np.select([~hit,q==0,abs(discrepancy)<=.5,discrepancy>0],[0,1,2,3],4).astype("u1")
    count = np.bincount(mark.ravel(),minlength=5)
    require(count[2]>0 and int(count[2:].sum())==int((hit&(q>0)).sum()),"model support")
    return dict(checksum=zlib.crc32(mark.tobytes()),count=count.tolist())


def view(i, meta, raw):
    entry = meta["sample"]
    require(i==entry["index"] and meta["origin"]=="development" and not meta["live"] and
            meta["frames"]==8 and not meta["accuracy_verified"] and len(raw)==640*480*7 and
            zlib.crc32(raw)==meta["sensor_crc"],"exposure integrity")
    image = np.frombuffer(raw, wire.DTYPE).reshape(480,640)
    q, c = image["disp_q"],image["conf"]
    use = wire.reliable(q,c) & ((c&64)!=0)
    require(np.array_equal(use,(q>0)&(q<6144)&((c&82)==66)),"panel confidence mask")
    native = np.where(use,q,0).astype("<u2")
    # Faithfully run the actual panel reference on the last E97 exposure.
    # Only the upper colour index is kept. No raw or rectified camera bytes.
    level = (reduce_pixels(image)>>4).astype(np.uint8)
    require(level.shape==(240,320) and level.max()<len(HEAT),"unexpected bin")
    # Compare two *display-only* implementations. This computation cannot
    # change the frozen solver records or reveal any luma or colour bytes.
    word = candidate.cells(image)
    active,_ = candidate.layers(word)
    require(not np.any(active & ~use) and np.array_equal(word & 15,reduce_pixels(image)&15),
            "coloured missing position or changed luma")
    old = np.repeat(np.repeat(level != 0,2,0),2,1)
    detail = dict(words=packed((word >> 4).astype("<u2")),painted=int(active.sum()),
                  kept=int((old & use).sum()),spill=int((old & ~use).sum()))
    cam = meta["cam"]
    require(abs(cam["d_cx"])<.000001 and cam["fx"]==cam["fy"],"non-rectified frame")
    intrinsics = [float(cam[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx")]
    fit = box(meta)
    audit = check_surfaces(fit,native,intrinsics)
    return dict(n=i+1,split=entry["partition"],tier=entry["tier"],cam=intrinsics,
                fit=fit,check=audit,q=packed(native),bin=packed(level),candidate=detail,
                points=int(use.sum()),blocks=int(np.count_nonzero(level)))


def records():
    index, packets = review_history.load()
    require(index["phase"]=="ready" and not index["live"] and
            index["static_digest"]==review_history.CHECKSUM[:12] and
            len(packets)==len(index["items"])==27, "archive integrity")
    data = [view(i,*pair) for i,pair in enumerate(packets)]
    require([r["split"] for r in data]==["measured"]*10+["earlier"]*11+["empty"]*6,"partition order")
    measured = [t["fit"] for t in data[:10]]
    require(all(measured) and sum(t["passed"] for t in measured)==2 and
            sum(t["five"] for t in measured)==0 and
            sum(t["fit"] is not None for t in data)==19 and
            not any(t["fit"] for t in data[-6:]), "wrong denominators")
    errors = np.asarray([t["err"] for t in measured])
    summary = index["summary"]["measured"]["review"]
    for p,key in ((50,"median_pct"),(90,"p90_pct")):
        require(np.allclose(np.percentile(errors,p,axis=0),summary[key],atol=.00001),"quantiles")
    def attach(ident,states,crc,stats):
        n=stats["index"]-1
        sample=packets[n][0]
        require(ident==sample["sample"]["ref"] and crc==sample["sensor_crc"] and
                stats["full"]["counts"]["last"]==data[n]["points"] and
                stats["partition"]==data[n]["split"] and stats["tier_mm"]==data[n]["tier"]
                and ("interior" in stats)==bool(data[n]["fit"]) and "visibility" not in data[n],
                "other temporal record")
        key="interior" if data[n]["fit"] else "full"
        v=stats[key]
        data[n]["visibility"]=dict(mask=packed(states),area=key,n=v["pixels"],
            stable=v["counts"]["stable"],never=v["counts"]["never"],last=v["counts"]["last"],
            recovered=v["counts"]["recovered"],whole=stats["full"]["counts"]["stable"])
    observations(attach)
    require(all("visibility" in r for r in data),"missing observations")
    return dict(data=data,heat=HEAT,candidate=candidate.palette().tolist(),
                median=numbers(summary["median_pct"]),
                p90=numbers(summary["p90_pct"]))


def build():
    require(UI.resolve()==UI and DEST.resolve()==DEST,"redirected output")
    UI.mkdir(exist_ok=True,parents=True)
    page = (HERE/"field_twin.html").read_text("utf-8")
    kernel = (ROOT/"software/host_pc/geometry_v11/studio/q6-heat.js").read_text("utf-8")
    script = kernel+"\n"+(HERE/"field_twin.js").read_text("utf-8")
    require(page.count("@ROLL@")==1 and page.count("@SCRIPT@")==1 and
            "</script" not in script.lower(), "template")
    roll = records()
    content = json.dumps(roll,allow_nan=False,separators=(",",":")).replace("<","\\u003c")
    result = page.replace("@SCRIPT@",script).replace("@ROLL@",content)
    require(all(x not in result.lower() for x in ("http://","https://","file:","d:/","d:\\","c:/",
            "raw_left","raw_right","sensor_digest","hallway_","blind_eval","data:image","<img ")),
            "non-local resource, path or identity")
    with tempfile.TemporaryDirectory(dir=UI) as temp:
        temp_path = Path(temp)/"view.html"
        temp_path.write_text(result,encoding="utf-8")
        temp_path.replace(DEST)
    print("PASS 27 development observations, 19 models, 2 refusals, 6 empty scenes")
    print("Display samples: median native / 2x2",np.median([r["points"] for r in roll["data"]]),
          np.median([r["blocks"] for r in roll["data"]]))
    print(DEST.name,DEST.stat().st_size,hashlib.sha256(DEST.read_bytes()).hexdigest())


if __name__=="__main__":
    build()
