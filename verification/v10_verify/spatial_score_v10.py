"""Independent visibility and error accounting after all predictions are sealed."""
from spatial_inputs_v10 import (ROOT,Path,SIM,OUT,PACK,np,cv2,sha,get,store,require,
                    fingerprint,cameras,transform,folder,decode,sys)
from spatial_sweep_v10 import pins
from placement_matrix import trace,box
from udp_contest_v9 import reliable
from geometry_v10 import q6_regions as regions

def target(m):
    fx,fy,cx,cy,B,d0=[m["cam"][k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx")]
    x,y=m["size"]
    rows,cols=np.indices((y,x),dtype="f")
    u,v=(cols-cx)/fx,(rows-cy)/fy
    model=box(m)
    mask,z,face,_=trace(u,v,0.,model)
    height=model[3]
    n=model[0][2]
    table=-(n[0]*u+n[1]*v+n[2])/height
    inv=np.where(mask,1./np.maximum(z,1.),np.maximum(1./6000.,table))
    D=fx*B*inv+d0
    # Compare the first right-eye intersection with the left-eye surface.
    hit,zr,_,_=trace(u-B*inv,v,B,model)
    valid=(cols-D>=7)&(cols<x-8)&(rows>=8)&(rows<y-8)&(D>0.)&(D<95.)
    visible=valid&np.where(mask,hit&(abs(zr-z)<=.025),~hit)
    hidden=valid&~visible
    inner=cv2.erode(mask.astype("u1"),np.ones((15,15),"u1")).astype(bool)
    strip=cv2.dilate(mask.astype("u1"),np.ones((15,15),"u1")).astype(bool)
    return D,dict(object=mask&visible,interior=inner&visible,
        edge=mask&~inner&visible,border=strip&~mask&visible,hidden=hidden,
        support=visible&~strip&(table>1./5500.))

def summarize(q,c,a,b,d,zones):
    ok=reliable(q,c)
    color=regions.select(regions.observe(a,b,q,c))
    require(not np.any(color&~ok),"display selects invalid")
    err=abs(q.astype("f")/64.-d)
    result={}
    for name,area in zones.items():
        rec=dict(total=int(area.sum()))
        for tag,mask in (("accepted",ok),("colored",color)):
            delta=err[area&mask]
            x=dict(n=len(delta))
            if name!="hidden":
                x.update(sum=float(delta.sum(dtype=float)),le1=int((delta<=1.).sum()),
                         le25=int((delta<=.25).sum()),bad=int((delta>2.).sum()))
            rec[tag]=x
        result[name]=rec
    return result

def pool(rows,methods):
    result={}
    for method in methods:
        a={}
        for zone in rows[0]["trials"][method]:
            group=[r["trials"][method][zone] for r in rows]
            n=sum(r["total"] for r in group)
            merged=dict(count=n)
            for channel in ("accepted","colored"):
                x={k:sum(r[channel][k] for r in group) for k in group[0][channel]}
                frac=lambda k:round(x[k]*100./n,5) if n else None
                y=dict(selected_pct=frac("n"))
                if zone!="hidden":
                    y.update(correct_pct=frac("le1"),quarter_pct=frac("le25"),bad_pct=frac("bad"),
                             mae=round(x["sum"]/x["n"],6) if x["n"] else None)
                merged[channel]=y
            a[zone]=merged
        result[method]=a
    return result

def score(name,sig):
    d=folder(name)
    p=d/"index.json"
    require(sha(p)==sig,"not committed")
    data=get(p)
    require(data["ledger"]==sha(d/"rows.jsonl") and data["sources"]==pins() and
            data["train_only"] and not data["physical"],"profile changed")
    plan=get(PACK/"design.json")["training"]
    rows=[]
    for j,(key,h,l,r) in enumerate(cameras(data["scale"])):
        if data["tag"]=="pilot" and j>=2:break
        truth,zones=target(plan[int(key[-7:-4])])
        for mode in data["lighting"]:
            entry=data["rows"][len(rows)]
            a,b=transform(l,r,mode,j)
            require(entry["j"]==j and entry["source"]==h and key==entry["key"] and entry["exposure"]==mode
                and fingerprint(a,b)==entry["sensor"],"sensor mismatch")
            records={}
            for method in data["methods"]:
                q,c=decode(d,entry,method)
                records[method]=summarize(q,c,a,b,truth,zones)
            rows.append(dict(j=j,key=key,exposure=mode,trials=records))
    require(len(rows)==len(data["rows"]),"denominator")
    results={}
    for tag in data["lighting"]:
        for group in ("all","white","carton"):
            selected=[r for r in rows if r["exposure"]==tag and (group=="all" or r["key"].startswith(group+"_"))]
            if selected:results[tag+"_"+group]=pool(selected,data["methods"])
    out=dict(name=name,sha=sig,rows=rows,pooled=results,train_only=True,physical=False,
           scoring=sha(Path(__file__)),color=regions.version(),profile=data["tag"])
    print("SCORE",name,store(OUT/(name+".json"),out,True))
    for t in data["lighting"]:
        print(t,"objOK1 / gross / MAE / rimOK1 / colorOK1 / wrongColor>2 / deskOK1 / hiddenColor")
        for key,g in results[t+"_all"].items():
            a=g["object"]["accepted"]
            c=g["object"]["colored"]
            print(key,a["correct_pct"],a["bad_pct"],a["mae"],g["edge"]["accepted"]["correct_pct"],
                  c["correct_pct"],c["bad_pct"],g["support"]["accepted"]["correct_pct"],
                  g["hidden"]["colored"]["selected_pct"])

if __name__=="__main__":score(*sys.argv[1:])

