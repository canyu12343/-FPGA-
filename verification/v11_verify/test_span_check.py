"""Use two development backgrounds. Compare repeated and crossed associations."""
from pair_admission import measurements,SINGLE,DRIFT,m,get,sha,Path,WORK,require,np,store
from dev_pixels import stamp
from geometry_v11.span_check import consistency
import sys


def run(source,criterion=consistency):
    stats={k:[] for k in ("same","wrong")}
    it=iter(measurements(source))
    def pair(a,b,mode):
        n=stats[mode]
        if not a[-1] or not b[-1]:n.append(dict(compatible=False));return
        cam=dict(zip(m.PARAMS,a[1]["table"]["cam"]))
        n.append(criterion(a,b,cam))
    for material in ("carton","white"):
        for i in range(10):
            ((k,a),(_,b),(_,c),(_,d))=[next(it) for _ in range(4)]
            require(k==material+"_%03d.npz"%(8*i+4),"camera order")
            pair(a,b,"same")
            pair(c,d,"same")
            if i==0:first=(b,d)
            else:
                pair(prev[0],b,"wrong")
                pair(prev[1],d,"wrong")
            prev=(a,c)
        pair(a,first[0],"wrong")
        pair(c,first[1],"wrong")
    for k,v in stats.items():
        z=np.asarray([x["discrepancy"] for x in v if "discrepancy" in x])
        print(k,len(v),sum(t["compatible"] for t in v),np.percentile(np.max(z,axis=1),[0,50,90,100]).round(2))
    return stats


if __name__=="__main__":
    path=WORK/("consistency_"+stamp()+".json")
    a,b=run(SINGLE),run(DRIFT)
    print(path.name,store(path,dict(train=True,nominal=a,changed=b,script=sha(Path(__file__)),
              check=sha(Path(sys.modules[consistency.__module__].__file__))),True))
