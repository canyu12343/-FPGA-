"""Mask votes on sealed, simulated FPGA observations, without renderer labels."""
from sector_predict import path,source,SETS,Path,get,store,sha,require,np,argparse,WORK,wire,time
from geometry_v11 import dense_support as model
import hashlib

NAMES=model.METHODS


def signature():
    return {p.name:sha(p) for p in (Path(__file__),Path(model.__file__),
           Path(__file__).with_name("sector_predict.py"),Path(wire.__file__))}


def record(a):
    mask=model.evaluate(a["disp_q"],a["conf"])
    valid=wire.reliable(a["disp_q"],a["conf"])
    expect=(a["conf"]&0xc0)>>5
    require(np.array_equal(mask&7,np.where(valid,expect|1,0)) and not np.any(mask[~valid]),
            "altered disparity eligibility")
    n=[int(valid.sum()),int(np.count_nonzero(valid&(a["conf"]&64!=0)))]
    return mask,dict(digest=hashlib.sha256(memoryview(mask)).hexdigest(),n=n)


def dest(key,tag):
    require(tag.isalnum(),"bad label")
    return path(key)/("dense_"+tag+".json")


def run(key,tag):
    target=dest(key,tag)
    require(not target.exists(),"refuse overwrite")
    pins=signature()
    n,m=SETS[key]
    entries=[]
    start=time.perf_counter()
    for k in range(n):
        g=path(key)/("group_%02d"%k)
        p=g/"summary.json"
        v=get(p)
        require(v["inputs"]["generated_in_memory"] and not v["inputs"]["physically_captured"]
                and v["k"]==k and len(v["frames"])==m,"not a development exposure")
        predictions=[]
        for row in v["frames"]:
            _,rec=record(source(g,row))
            predictions.append(dict(frame=row["seq"],pixel=row["hash"],**rec))
        entries.append(dict(source=sha(p),rows=predictions))
        if not (k+1)%4:print("PREDICTED",key,k+1,flush=True)
    require(pins==signature(),"changed inputs")
    pin=store(target,dict(code=pins,methods=NAMES,development=True,physical=False,groups=entries),True)
    print("SEALED",key,pin,round(time.perf_counter()-start,1),flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("label")
    cli.add_argument("series",nargs="+",choices=list(SETS))
    args=cli.parse_args()
    for s in args.series:run(s,args.label)
