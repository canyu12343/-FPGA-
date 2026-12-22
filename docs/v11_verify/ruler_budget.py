"""Score-only consistency bounds. No estimate, parameter or label is written back.

If one universal change of scale were allowed on a SINGLE observation, what
is the least possible maximum relative error keeping all directions, shape
ratios and a common rig origin? This is an oracle lower bound, never a fit.
"""
from pathlib import Path
from dev_pixels import RESULTS,require,store,stamp,np,sha
import contact_history
import review_history


def feasible(ratios,powers,t):
    # Observed / reference for a 1D quantity is k*r and for volume k^3*r.
    low=((1.-t)/ratios)**(1./powers)
    high=((1.+t)/ratios)**(1./powers)
    return bool(np.max(low)<np.min(high))


def floor(ratios):
    x=np.asarray(ratios,dtype=float)
    require(x.shape in ((3,),(4,),(5,)) and min(x)>0. and np.isfinite(x).all(),"invalid ratios")
    powers=np.array([1.,1.,1.,3.,1.])[:len(x)]
    lo,hi=0.,1.
    for _ in range(55):
        mid=.5*(lo+hi)
        if feasible(x,powers,mid):hi=mid
        else:lo=mid
    return 100.*hi


def run():
    require(abs(floor([1.1,.9,1.])-10.)<1e-8 and floor([2.,2.,2.,8.,2.])<1e-8,"scale controls")
    ref=review_history.records()
    _,trial=contact_history.records(ref)
    order=sorted([k for k,(_,v) in trial.items() if v and v["partition"]=="measured"],
                 key=lambda k:(trial[k][1]["tier_mm"],k))
    require(len(order)==10,"coverage")
    rows=[]
    for n,key in enumerate(order):
        a=trial[key][1]
        level={500:1.,1000:1.5,2000:2.,3000:3.}[a["tier_mm"]]
        d=dict(group=n+1,tier=a["tier_mm"],limit=level)
        for name in ("initial","review","walls","support"):
            r=(ref[1][key][1] if name=="initial" else a)[name]
            q=1.+np.asarray(r["signed_pct"])/100.
            require(len(q)==5 and np.isclose(np.prod(q[:3]),q[3]),"not a common volume convention")
            d[name]=dict(original=np.abs(q-1.).tolist(),minimax_pct=[floor(q[:m]) for m in (3,4,5)])
        rows.append(d)
        print(d["group"],d["tier"],np.round(d["review"]["minimax_pct"],3),
              np.round(d["support"]["minimax_pct"],3))
    for name in ("initial","review","walls","support"):
        print(name,"max count for 3/4/5",
              [sum(int(r[name]["minimax_pct"][i]<r["limit"]) for r in rows) for i in range(3)])
    result=RESULTS/("scale_bound_"+stamp()+".json")
    print(result.name,store(result,dict(development_only=True,blind_opened=False,
          oracle_diagnostic=True,estimates_modified=False,measured_groups=rows,
          program=sha(Path(__file__)),input=[review_history.CHECKSUM,contact_history.CHECKSUM])))


if __name__=="__main__":run()
