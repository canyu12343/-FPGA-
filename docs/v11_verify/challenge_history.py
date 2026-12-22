"""Join sealed challenge observations without replaying or selecting sensor files.

Fixed engineering test numbers, including the two runs that failed the original
negative-control gate. Never substitutes engineering labels for actual imagery.
"""
from dev_pixels import require,sha,get,RESULTS,np

CACHE="92ce769279d4845a97875bd1468dcef9fc852bb687001739bd8683b15cc1dad5"
BINDINGS=(
    (("handling_prediction_20261223_070609_676409.json","05e75d3a53fa4e6060815e890ebbb9d1deb40ab3a6ec05b57317081362419c65"),
     ("handling_score_20261223_070609_816915.json","9b4d60c5a6572354c4716c9ea7c24815e4333e106924ea35b89a353e3508257f")),
    (("handling_static_20261223_070620_931020.json","770c1f96e51ee48fef618c992ba31638e1ba6da6bd1fdf47f8d2d845a3d3cbda"),
     ("handling_static_score_20261223_070621_048535.json","cd3dd789f72e602c7bd7b510ed93f000a44fa680c7834466c3e08cfc45958114")),
    (("handling_prediction_20261223_071736_605829.json","0b22abbffe4bcfe71fe8dcde6c76aa097fb5144c852eb53f5bc1d4b13f5bbf9d"),
     ("handling_score_20261223_071736_783341.json","5f9f88bd613de5ad2994c1ca32e02a63dd8a2e979d9c18454fa52a6cbe2c00f2")),
    (("handling_static_20261223_071734_029101.json","5bcc6a1489ab71135ac582c3224c4063fe27fd79c65d54c9ad9a3d8a6d846813"),
     ("handling_static_score_20261223_071734_216583.json","0506bc07662597a4715c49307a85182d74afb0be8d7a95a49004796b8561f21c")),
)


def read(pair):
    name,sig=pair
    f=RESULTS/name
    require(f.resolve()==f and f.is_file() and sha(f)==sig,"missing sealed stress record")
    data=get(f)
    require(data["synthetic"] and not data["camera"],"stress scope")
    return data


def joined(k):
    files=BINDINGS[k]
    models,score=map(read,files)
    main=k%2==0
    versions=models["versions"] if main else models["software"]["primary"]
    require(versions["cache"]==CACHE and len(models["rows"])==64 and
            (score["prediction"],score["sha" if main else "digest"])==files[0],"wrong stress basis")
    if main:
        require(len(score["rows"])==64 and
                sum(len(s.get("independent",())) for s in models["rows"])==320,"frame count")
    return models["rows"],score


def records():
    original,before=joined(0)
    first,control=joined(1)
    new,after=joined(2)
    last,second=joined(3)
    result=[]
    for i,(old,now) in enumerate(zip(before["rows"],after["rows"],strict=True)):
        which=(old["mode"],old["band"])
        require(which==(now["mode"],now["band"]) and original[i]["original"]==new[i]["original"],
                "different initial observation")
        r0,r1=control["details"][i],second["details"][i]
        for row,log in ((r0,first[i]),(r1,last[i])):
            require((row["mode"],row["band"])==which and row["i"]==i and
                    row["ok"]==("model" in log),"invalid static pairing")
        if r1["ok"]:
            require(r0["ok"] and first[i]["model"]==last[i]["model"] and
                    now["review"] and np.allclose(now["review_pct"],r1["main"]),"changed hull")
        if i<40:
            require(old["initial"]==now["initial"] and
                    now["review"]==r1["ok"],"positive coverage or route discrepancy")
        result.append(dict(id=i,material=which[0],band=which[1],valid=i<40,
                    first=now.get("error_pct"),review=r1.get("main"),sample=now.get("eligible",0),
                    auto=[old["initial"],now["initial"]],static=[r0["ok"],r1["ok"]],
                    cause=r1["reason"],prior=first[i].get("model",{}).get("dims"),
                    dims=last[i].get("model",{}).get("dims")))
    removed=[r["id"] for r in result if r["static"]==[True,False]]
    require(removed==[27,30,44,54] and
            [r["id"] for r in result if r["auto"]==[True,False]]==[44] and
            all(not r["auto"][1] and not r["static"][1] for r in result[40:]),"unexpected change")
    summary=after["summary"]["counts"]
    require(sum(row["sample"] for row in result)==summary["two_votes"] and
            summary["cases"]==40 and summary["controls"]==24 and summary["pass_review"]==15,
            "incomplete stress run")
    return dict(summary=summary,rows=result,sha=CACHE,scores=[b[1][1] for b in BINDINGS])


if __name__=="__main__":
    r=records()
    print("PASS paired stress",r["summary"])
