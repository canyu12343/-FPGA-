"""Choose a measured Q6 from a 2x2 cell for a decimated local output. Never used as input to measurement."""
from sector_predict import path,source,study,signature,SETS,Path,get,store,sha,require,np,argparse,WORK
import hashlib

METHODS=("upper_left","native","correlated","choose","median","supported","majority","peak_pair")
BLANK=np.uint16(65535)


def patch(a):
    return a.reshape(240,2,320,2).transpose(1,3,0,2).reshape(4,240,320)


def select(a):
    q=a["disp_q"]
    good,agree,peak=study.masks(q,a["conf"])
    x=patch(q)
    yield np.where((x[0]>0)&(x[0]<6144),x[0],BLANK)
    yield np.where(good[::2,::2],x[0],BLANK)
    y=np.where(patch(agree),x,BLANK)
    yield y[0]
    yield y.min(axis=0)
    b=np.sort(y,axis=0)
    # Lower median of all present values.
    out=np.where(b[2]!=BLANK,b[1],b[0])
    yield out
    # A pair means adjacent order statistics within 1px. Of multiple supported
    # pairs use the more central one if available. Output the lower measured q.
    valid=(b[1:]!=BLANK)&((b[1:]-b[:-1])<=64)
    z=np.where(valid[1],b[1],np.where(valid[0],b[0],np.where(valid[2],b[2],BLANK)))
    yield z
    yield np.where((valid[1]&(valid[0]|valid[2])),b[1],BLANK)
    high=np.sort(np.where(patch(peak),x,BLANK),axis=0)
    valid=(high[1:]!=BLANK)&((high[1:]-high[:-1])<=64)
    yield np.where(valid[1],high[1],np.where(valid[0],high[0],np.where(valid[2],high[2],BLANK)))


def digest(a):return hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()


def dest(key,label):
    require(label.isalnum(),"new tag")
    return path(key)/("display_predictions_"+label+".json")


def run(key,label):
    dst=dest(key,label)
    n,m=SETS[key]
    require(not dst.exists(),"existing")
    records=[]
    pin=signature()|{Path(__file__).name:sha(Path(__file__))}
    for j in range(n):
        d=path(key)/("group_%02d"%j)
        file=d/"summary.json"
        v=get(file)
        require(v["inputs"]["generated_in_memory"] and not v["inputs"]["physically_captured"] and
                len(v["frames"])==m and v["k"]==j,"synthetic only")
        rows=[]
        for r in v["frames"]:
            rows.append(dict(i=r["seq"],source=r["hash"],coded=dict(zip(METHODS,
                         map(digest,select(source(d,r))),strict=True))))
        records.append(dict(origin=sha(file),rows=rows))
    print("SEALED",key,n*m,store(dst,dict(inputs=records,code=pin,physical=False)),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("groups",nargs="+",choices=list(SETS))
    a=p.parse_args()
    for key in a.groups:run(key,a.label)
