"""Materialise the already sealed development windows once in raw source order.

Full integrity check against the original predictions and scores. The binary
snapshots contain no scene or label metadata, no dimensions and no distance.
Only a redirection of the development reader is allowed here; signature() is
over all four arrays. Held out data is deliberately absent.
"""
from support_scan import (ROOT,SIM,OUT,Path,datetime,BASE,CONTROLS,checked_bank,frames,
    signature,sha,check,np,save,json,model,cv2,evaluate,pinned,N,collections,argparse)
HERE=Path(__file__).resolve()
PIN=OUT/"support_hw_20261220_222420_495148.json"
HASH="113347c5a110e1a1c73686fb4f0b3f7ec62893a7d7811cfbeadb13152e34cc25"
W,H=640,480
LOCATION=SIM/PIN.stem
STORE=SIM/("desk_dev_"+PIN.stem[11:])
COUNT=W*H


def sealed():
    index=LOCATION/"index.json"
    check(sha(PIN)==HASH,"unexpected experiment")
    report=json.loads(PIN.read_bytes())
    check(report["index"]==sha(index) and report["train_only"] and report["physical"]==False,"pin")
    m=json.loads(index.read_bytes())
    check(m["scope"]==list(N) and m["sources"]==pinned(),"not the development group")
    return m


def lookup(name,hashvalue):
    f=LOCATION/name
    check(sha(f)==hashvalue,"tampered metadata")
    return json.loads(f.read_bytes())


def path_for(key):
    check(len(key)==64 and set(key)<=set("0123456789abcdef"),"not a digest")
    return STORE/(key+".raw")


def read_pixels(key):
    path=path_for(key)
    a=path.read_bytes()
    check(len(a)==5*COUNT,"raw file")
    def part(pos,kind="u1"):return np.frombuffer(a,dtype=kind,offset=pos*COUNT,count=COUNT).reshape(H,W)
    data=part(0),part(1),part(2,"<u2"),part(4)
    check(signature(data)==key,"invalid image")
    return data


def cache():
    m=sealed()
    STORE.mkdir(exist_ok=True)
    seen=set()
    names=set()
    rasters={}
    for target in BASE:
        root,g=checked_bank(target)
        for key,data,cam in frames(CONTROLS,g["groups"]):
            name="_".join(map(str,key))+".json"
            row=lookup(name,m["files"][name])
            check(key==tuple(row["key"]) and list(data[2].shape)==row["shape"] and
                  cam==row["cal"] and signature(data)==row["raw"] and name not in names,"raster")
            names.add(name)
            if row["shape"]==[480,640]:
                path=path_for(row["raw"])
                if not path.exists():
                    with path.open("xb") as f:
                        for image in data:f.write(image.tobytes())
                seen.add(row["raw"])
                images=read_pixels(row["raw"])
                check(row["output"]==model(*images[2:]),"algorithm mismatch "+name)
                rasters[name]=row["raw"]
            if len(names)%100==0:print(datetime.now(),len(names),len(seen),flush=True)
    check(names==set(m["files"]) and m==sealed() and len(rasters)==572,"incomplete")
    report=evaluate(LOCATION,m)
    check(report==json.loads(PIN.read_bytes()),"changed scores")
    manifest=dict(entries=rasters,unique=len(seen),train_only=True,pin=HASH,reader=sha(HERE))
    path=STORE/"index.json"
    if not path.exists():save(path,manifest)
    check(json.loads(path.read_bytes())==manifest,"stale directory")
    print("PASS",path,sha(path),len(seen),flush=True)


def verified():
    m=sealed()
    archive=json.loads((STORE/"index.json").read_bytes())
    check(archive["reader"]==sha(HERE) and archive["pin"]==HASH and archive["train_only"],"cache")
    catalog={}
    for name,h in m["files"].items():
        row=lookup(name,h)
        if row["shape"]==[480,640]:catalog[name]=row
    check(archive["entries"]=={n:r["raw"] for n,r in catalog.items()},"different observations")
    return catalog


if __name__=="__main__":
    cv2.setNumThreads(1)
    cache()
