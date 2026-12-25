"""Rescore historical predictions, preserving sensor identity and auxiliary inputs.

No GT arrays or dimensions enter these functions. Descriptive keys here align
sealed results only. Do not use filenames to select a method at inference.
"""
from dev_pixels import get,store,sha,require,SIM,INDEX,INPUT_SHA,HD_LOG,HD_INDEX,RTL,OUT,ROOT,np
from silhouette_seed_v10 import geometry,unpack
from collections import Counter
VG=SIM/"select_strips_vga_20261221_135110_083154.json"
HD=SIM/"rtl_geometry_20261221_152929_824587/index.json"
ANCHOR={
    VG:"3dcb24c5dcc104190eea8be761ee45da0c9766657ab267e56770f9a21fc73744",
    HD:"9fcb07ad7d5076937d063b8be72bd08b2c1cb490d6396ca6653e766cd54208d1",
    SIM/"v9_baseline.json":"067fe89bb34b37bfbb1cd893eeb68622b26ed5d45a4bd6149dfb9286dab354e7",
    SIM/"local_vga_20261221_131827_546632.json":"0f88a01baa67c6f88ce544157305e8d867e254801a864ec113bcd40b779bd2a4",
    SIM/"location_a.json":"230f0ac3e274dd0476d65b4a3a71c840cdf687a271b331ece53af626b57661a7",
    OUT/(RTL.name+".json"):HD_LOG
}
FIXED={
    "empty":("desk_profile_20261221_205529_563451","afc1253ac624e9ccd509b77d6b0768508dfbd4fc5dd11170278addface21afe3"),
    "empty_shift":("desk_profile_20261221_210458_916712","6cc38bc3bf7d8d79c32363d65a3fb6a4d34e431098121da148c51cb090c661fc")
}
MULTI={
    "pair":("duo_rig_20261221_210845_050121","e24b9e0cdce2cbbc1db11956cab10141a029dcdb974ad0f832566d08f86322ca","empty"),
    "pair_shift":("duo_rig_20261221_211103_248229","391c595aa484463016654d798d8e4427b9d475920586f923b4664730c09d3e3f","empty_shift")
}
def checked(p,h=None):
    require(sha(p)==(h or ANCHOR[p]),"unsealed predictions: "+p.name)
    r=get(p)
    require(r["train_only"] is True and r["physical"] is False,"non-development file")
    return r

def old_station(b):
    from optical_trial import BASE,checked_bank
    bank={m["sha256"]:d/n for t in BASE for d,u in [checked_bank(t)] for n,m in u['files'].items()}
    for k,v in b.items():
        if not v["station"]:continue
        p=bank[v["sealed"]]
        r=get(p)
        require(sha(p)==v["sealed"] and r["input"]==v["raw"] and
                v["station"]==r["prior"]["dimensions_mm"],"old workstation mismatch")
        yield k,r["prior"]

def shape(s,station=None):
    if s["state"]=="unresolved":return {"reason":s.get("reason","unresolved")}
    if s["state"]=="v9_retained":
        h=station or s["station"]
        require(h["dimensions_mm"]==s["station"]["dimensions_mm"],"station mismatch")
    else:
        require(s["state"]=="diagnostic","unknown stage")
        h=s["candidate"]
    return dict(dims=h.get("dimensions_mm",h.get("spans_mm")),center=h["xyz_mm"],reason=s["state"])

def tables():
    require(sha(INDEX)==INPUT_SHA and sha(RTL/"index.json")==HD_INDEX,"input index")
    inputs=get(INDEX)
    s=checked(VG)["rows"]
    b=checked(SIM/"v9_baseline.json")["data"]
    station=dict(old_station(b))
    require(len(station)==34,"missing station records")
    rows=[]
    for i in range(572):
        k=str(i)
        identity=inputs[k]["raw"]
        require(identity==s[k]["digest"]==b[k]["raw"],"wrong VGA pixels")
        rows.append(dict(group="vga",i=i,source=identity,camera=inputs[k]["cal"],**shape(s[k]["shape"],station.get(k))))
    stand=[]
    for row in rows:
        old=station.get(str(row["i"]))
        h=dict(dims=old["dimensions_mm"],center=old["xyz_mm"]) if old else {}
        stand.append(dict(group="vga",i=row["i"],source=row["source"],camera=row["camera"],**h))
    rig=get(RTL/"index.json")["rows"]
    logs=checked(OUT/(RTL.name+".json"))["samples"]
    for i,r in enumerate(checked(HD)["rows"][:82]):
        a=r["geometry"]["reviewed"]
        require(i+1==r["seq"] and r["source"]==logs[i]["sha"],"wrong RTL replay")
        base=dict(group="rtl",i=i,source=r["source"],camera=rig[i].get("cam"))
        rows.append(dict(base,**shape(a)))
        stand.append(dict(base,**(shape(a) if a["state"]=="v9_retained" else {})))
    return {"V10":rows,"V9_display":stand}

def additional():
    # These methods use an independently imaged empty table and/or another
    # pose. The extra information is visible in the report and never imputed.
    idx=get(RTL/"index.json")["rows"][:80]
    logs=checked(OUT/(RTL.name+".json"))["samples"]
    result={};inputs={}
    for name,(key,h) in FIXED.items():
        d=checked(OUT/(key+".json"),h)
        require(d["rig"]==RTL.name,"wrong replay")
        saved={}
        rows=[]
        for i,(a,b) in enumerate(zip(d["rows"],idx,strict=True)):
            require(a["source"]==logs[i]["sha"] and a["seq"]==i+1 and a["key"]==b["key"],"wrong frame")
            row=dict(group="rtl",i=i,source=a["source"],camera=b["cam"],ms=a["ms"])
            if a["ok"]:
                p=a["model"]
                q=np.asarray(p["fit"])
                require(not p["field_verified"],"board claim")
                world=unpack(p["start"]["table"])
                row.update(dims=q[3:].tolist(),center=geometry(q,world)[0].tolist())
                saved[a["key"]]=(row,world)
            rows.append(row)
        inputs[name]=saved
        result[name]=rows
    for name,(key,h,src) in MULTI.items():
        d=checked(OUT/(key+".json"),h)
        require(tuple(d["single"])==FIXED[src] and len(d["rows"])==40,"missing paired input")
        records=[]
        for j,r in enumerate(d["rows"]):
            require(len(r["keys"])==2,"pair")
            for m,k in enumerate(r["keys"]):
                a,sc=inputs[src][k]
                row=dict(group="rtl",i=a["i"],source=a["source"],camera=a["camera"],pair=j,ms=r["ms"])
                if r["ok"]:
                    fit=r["fit"]
                    q=np.array(fit["poses"][m])
                    require(not fit["field_verified"] and np.allclose(np.sort(q[3:5]),np.sort(fit["spans"][:2]))
                            and q[5]==fit["spans"][2],"wrong shared spans")
                    row.update(dims=q[3:].tolist(),center=geometry(q,sc)[0].tolist())
                records.append(row)
        require(len(set(r["i"] for r in records))==80,"improper pairing")
        result[name]=records
    return result
