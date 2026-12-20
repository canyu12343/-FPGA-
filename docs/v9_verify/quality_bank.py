"""Keep image arrays, estimates, and labels separate. No held-out or field inputs."""
from train_proposals import (roster,read_bank,inputs as pose_inputs,PACK,sources as pose_hashes)
from fit_vga_far import (ROOT,OUT,sha,save,cv2,np,json,masked,far_data,validate,evaluated,measurement_gate)
from compare_runtime_fit import manifests,inputs,LEVELS
from pathlib import Path
from datetime import datetime
HERE=Path(__file__).resolve()
PAIRED={
    "near_vga":"9d2f54ec43d7d67836ded10260e3469a992f475d75cac8c0db8fa7e4a687b7b4",
    "texture":"df610746515111d792d363e85c32d5b7d4591e4225b66e1867ec20e4d42ad47e",
    "photo":"2682c4bdae15813053b10a368d3a8cdd59d1531eb80b74420635f5f87e7c9a61"}
FIRST=OUT/"fit_numeric_20261220_170126_342104.json"
SECOND=OUT/"vga_fit_20261220_180010_050838.json"
POSE=PACK.parent/"measured_20261220_180504_360307"
PIN="75f99be7acd0279457a98135571604341f8a8b7a24a8ec0b846e501ad881d307"


def metadata():
    if (sha(FIRST)!="ee78a674288178eaa47845440833b772f69d08cb1554a1d931dec140803199f2" or
        sha(SECOND)!="6ded10dbb2188d5aa0101226b14a6fbf9f91af6e93c306f91ad9c6de2bb17901" or
        sha(POSE/"proposals.json")!=PIN):raise ValueError("original proposal seal")
    return dict(controls=PAIRED,primary=sha(FIRST),far=sha(SECOND),poses=PIN)


def sources():
    return {**pose_hashes(),HERE.relative_to(ROOT).as_posix():sha(HERE)}


def cached(r):
    m=dict(valid=r["valid"],route=r["route"],publishable=r["release"])
    if m["valid"]:
        a,b,c=r["pred"]
        m.update(**r["pose"],plane_n=r["normal"],fit=r["geometry"],H_mm=c,W_mm=b,L_mm=a,
                 volume_mm3=a*b*c,volume_cm3=a*b*c/1000.)
    else:m.update(reject_reason=r.get("reason","invalid_fit"))
    return m


def observations():
    metadata()
    first=json.loads(FIRST.read_bytes())["groups"]
    for group,(digest,bank) in manifests().items():
        fp=OUT/("paired_m01_"+group)/"scenes.jsonl"
        if sha(fp)!=PAIRED[group]:raise ValueError("changed legacy diagnostics")
        paired=[json.loads(line) for line in fp.read_bytes().splitlines()]
        if len(bank)!=len(paired) or len(bank)!=40:raise ValueError("size")
        for i,(item,line) in enumerate(zip(bank,paired)):
            m=cached(line)
            x=first[group]["rows"][i]
            f=x["cached"]
            info=dict(item["info"],raised=True)
            y=evaluated(m,info)
            if (line["index"]!=i or x["sha256"]!=item["sha256"] or line["source"]!=item["sha256"] or
                any(f[k]!=v for k,v in y.items())):raise ValueError("cached geometry mismatch")
            yield dict(group=group,index=i,info=info,cam=item["cam"],sha256=item["sha256"],file=item["file"]),m
    v=validate(SECOND)
    base=ROOT/".sim_out/v9"/v["proposal_dir"]
    for i,item in enumerate(far_data()):
        m=json.loads((base/(item["sha256"]+".json")).read_bytes())
        yield dict(item,group="far_vga",index=i),m
    yield from read_bank(POSE)


def raster(item):
    g=item["group"]
    if g in PAIRED:return inputs(g,item["index"],item)
    if g=="far_vga":return masked(item["index"],item)
    if g in ("carton","white"):return pose_inputs(item)
    raise ValueError("unknown development source")


def row(item,m):
    info=item["info"]
    return dict(group=item["group"],index=item["index"],z=info["z"],raised=info["raised"],
                input=item["sha256"],**evaluated(m,info))


def counts(rows,allowed):
    pos=[r for r in rows if r["raised"]]
    neg=[r for r in rows if not r["raised"]]
    good=lambda r:bool(r.get("score") and r["score"]["passed"])
    return dict(positive=len(pos),negative=len(neg),within=sum(good(r) for r in pos),
                correct=sum(allowed(r) and good(r) for r in pos),wrong=sum(allowed(r) and not good(r) for r in pos),
                rejected=sum(not allowed(r) for r in pos),flat_accepted=sum(allowed(r) for r in neg))


def sets(rows):
    yield "all",rows
    for g in [*PAIRED,"far_vga","carton","white"]:
        cur=[r for r in rows if r["group"]==g]
        yield g,cur
        for z in sorted({r["z"] for r in cur}):
            yield g+str(z),[r for r in cur if r["z"]==z]
