from box_trial_refine_v10 import result,cases,summary,sources,ROOT,datetime,json,hashlib,Path
from geometry_v10 import box_native_v10 as n
def fingerprints():
    return dict(sources(),cpp=n.digest(n.SOURCE),dll=n.digest(n.MODULE),host=n.digest(Path(n.__file__)),
                parity=n.digest(Path(__file__)))
def main():
    name=datetime.now().strftime("boxdev_%Y%m%d_%H%M%S_%f")
    print(name,flush=True)
    path=ROOT/"board_test_kit/results_v10"/(name+".json")
    assert n.attach()
    src=fingerprints()
    handle=n.LIB
    baseline=[];rows=[];same=0
    for k,(g,cfg) in enumerate(cases()):
        n.LIB=None
        a=result(k,g,cfg)
        n.LIB=handle
        b=result(k,g,cfg)
        if {j:v for j,v in a.items() if j!="ms"}!={j:v for j,v in b.items() if j!="ms"}:
            print(k,sorted(j for j in a if a[j]!=b.get(j) and j!="ms"),flush=True)
        else:same+=1
        baseline.append(a);rows.append(b)
    assert src==fingerprints()
    with path.open("x",encoding="utf-8") as w:json.dump(dict(source=src,n=len(rows),same=same,train=True,
            synthetic=True,rows=rows,reference=baseline),w,sort_keys=True,indent=2,allow_nan=False)
    print('same',same,'hash',n.digest(path))
    summary(rows)
    print("reference median and p95 ms",n.np.percentile([a["ms"] for a in baseline],[50,95]).round(2))
    assert same==181
if __name__=="__main__":main()
