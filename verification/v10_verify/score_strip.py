"""Report fixed-method results. Keep unfit poses and later vetoes visible."""
from strip_trial import read,Path,sha,get,store,SIM,require,np,sys
from train_io import OUT
from score_line import summary,truth,dimensions,geometry,unpack
from collections import Counter

def score(name):
    tag,rows,bank,f=read(name)
    report=[]
    for k,z,key,m in truth(tag):
        by={}
        report.append(dict(i=k,z=z,key=key,box=bool(m),fits=by))
        if not m:continue
        for src,candidates in rows[k]["fits"].items():
            ref=bank[k][src]
            sc=unpack(ref["seed"]["table"])
            for a,q in dict(candidates,**ref["result"]).items():
                if a not in ("border","rims","strips","entry","tiles") or "q" not in q:continue
                p=np.array(q["q"])
                by[src+"_"+a]=dict(dimensions(p[3:],m,z),center_mm=float(np.linalg.norm(geometry(p,sc)[0]-m["center"])))
    require(len(report)==len(rows),"partial input")
    total=[r for r in report if r["box"]]
    groups=dict(all=total)
    for distance in (500,1000,2000,3000):groups[str(distance)]=[r for r in total if r["z"]==distance]
    for far in (False,True):
        for white in (False,True):
            label=("far_" if far else "near_")+("white" if white else "carton")
            groups[label]=[r for r in total if (r["key"][1] in ("white","far_vga","plain"))==white and (r["z"]>=2000)==far]
    stats={k:summary(t) for k,t in groups.items()}
    for g,result in stats.items():
        if g.isnumeric():continue
        for src in ("surface","edges"):
            arms=[result.get(src+"_"+k,{}) for k in ("entry","tiles","border","rims","strips")]
            print(g,src,*[f"{i.get('good',0)}/{i.get('n',0)}" for i in arms])
    file=OUT/("assess_"+name+".json")
    print(file,store(file,dict(train_only=True,physical=False,tag=tag,source=sha(f),scorer=sha(Path(__file__)),
                              groups=stats,rows=report),True))
if __name__=="__main__":
    for a in sys.argv[1:]:score(a)
