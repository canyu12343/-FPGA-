"""Post-hoc error accounting for the sparse single-correspondence check."""
from score_q6_witness import (records,truth,folder,SEEDS,STUDIES,store,OUT,stamp,
    np,cv2,need,sha,Path,sys,json,ROOT,H,W,rates,signed_support,reliable,
    grade,tabulate,compact,time)
from geometry_v10 import q6_regions as support

def policies(left,right,q,c):
    want=reliable(q,c)
    old=signed_support(q,c)
    t=time.perf_counter_ns()
    bits=support.observe(left,right,q,c)
    ms=(time.perf_counter_ns()-t)/1e6
    choices=dict(trust=want,signed=old,**support.masks(bits))
    for b in choices.values():
        need(not np.any(b&~want),"invalid sample")
    return choices,ms

def run(n,mode):
    need(mode in ("tune","check","all"),"subset")
    seeds={"tune":SEEDS[:1],"check":SEEDS[1:],"all":SEEDS}[mode]
    d=folder(n)
    rows=[]
    for seed,k,pack in records(n,seeds):
        if k=="normal_again":continue
        sel,ms=policies(*pack)
        rows.append(dict(seed=seed,case=k,grades=grade(k,pack[2],sel),ms=ms))
    s=tabulate(rows)
    elapsed=np.percentile([z["ms"] for z in rows[1:]],[50,90,100]).tolist()
    receipt=OUT/("q6cells_"+stamp()+".json")
    store(receipt,dict(cache=n,seeds=list(seeds),mode=mode,rows=rows,summary=s,
            physical=False,synthetic=True,ms_p50_p90_max=elapsed,
            source=sha(Path(__file__)),grader=sha(Path(__file__).with_name("score_q6_witness.py")),timing="single thread excluding first",version=support.version(),
            input={str(seed):sha(d/f"{seed}.json") for seed in seeds}))
    print(receipt.name,elapsed)
    compact(s)

if __name__=="__main__":run(*sys.argv[1:])
