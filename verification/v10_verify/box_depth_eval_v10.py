"""Exercise live geometry on existing, sealed VGA Parcel3D TRAIN predictions.
No labels, depth maps, scene IDs or box dimensions enter the estimator.
"""
from spatial_inputs_v10 import (ROOT,OUT,Path,np,cv2,sha,get,store,require,stamp,
                                fingerprint,cameras,transform,folder,decode,sys)
from spatial_sweep_v10 import pins,headroom
from geometry_v10 import (box_reconstruct_v10 as core,box_face_v10 as face,
                           q6_regions as cells,signal_panel as panel)
from udp_contest_v9 import reliable
from geometry_v10 import box_support_v10 as surface
import time
BANK=dict(main=('spatial_20261221_205515_231497','8d0c986a83802df94e046cc2a9107dd60273ae66dddbc9f7e7ce042cebf8bb73'),
          mixed=('spatial_20261221_212714_103124','473289944b23735129172b2e1df3c1bb59b57b4bbd84aa961126b327d0004105'))
KERNEL=Path(core.__file__).parent
def sources():
    files=[Path(__file__),Path(cells.__file__),Path(panel.__file__),face.native.SOURCE]
    files+=sorted(KERNEL.glob('box_*.py'))
    return dict(seals=pins(),code={p.name:sha(p) for p in files},kernel=sha(face.native.MODULE),rule=cells.version())
def archive(which):
    name,sig=BANK[which]
    d=folder(name)
    p=d/"index.json"
    require(sha(p)==sig,"not committed")
    data=get(p)
    require(data["ledger"]==sha(d/"rows.jsonl") and data["sources"]==pins() and
            data["train_only"] and not data["physical"] and data["scale"]==480,"profile changed")
    return d,data
def frames(light,method):
    d,data=archive('mixed' if light=='mixed' else 'main')
    records=[g for g in data["rows"] if g["exposure"]==light]
    require(len(records)==80 and method in data['methods'],"missing inputs")
    for j,(key,h,l,r) in enumerate(cameras(480)):
        entry=records[j]
        a,b=transform(l,r,light,j)
        require(entry["j"]==j and entry["source"]==h and key==entry["key"] and
                fingerprint(a,b)==entry["sensor"],"sensor mismatch")
        q,c=decode(d,entry,method)
        yield entry,a,b,q,c
def inputs(a,b,q,c):
    mask=cells.select(cells.observe(a,b,q,c))
    require(not np.any(mask&~reliable(q,c)),"untrusted")
    low,dim,glare,al,ar=panel.check_signal(a,b,False)
    left,right=(cv2.resize(panel.render_eye(x,True,low),(320,240),interpolation=cv2.INTER_AREA) for x in (a,b))
    return np.where(mask[::3,::3],q[::3,::3],np.uint16(0)),left,right,dim
def result(g,t,rec):
    dt=round(1000*(time.perf_counter()-t),2)
    if not rec:return dict(ms=dt,face=None)
    row={k:v for k,v in rec.items() if k not in ('side','points')}
    side=rec.get('side')
    row['side']={k:v for k,v in side.items() if k!='points'} if side else None
    for group in (rec,side):
        if not group:continue
        x,y,d=np.asarray(group['points'],int).T
        require((x%3==0).all() and (y%3==0).all() and (x>=0).all() and (y>=0).all()
                and (d>0).all() and np.array_equal(g[y//3,x//3],d),"old or invented points")
    return dict(ms=dt,face=row)
def trial(light,method,version='ordinary'):
    require(version in ('ordinary','support'),"version")
    require(face.native.attach(),"kernel")
    files=sources()
    path=OUT/("boxstream_"+stamp()+".json")
    print(path.stem,light,method,version,flush=True)
    rows=[]
    for entry,a,b,q,c in frames(light,method):
        headroom()
        g,left,right,dim=inputs(a,b,q,c)
        t=time.perf_counter()
        table=surface.solve(g) if version=='support' else None
        filtered=g if table is None else surface.isolate(g,table)
        f=core.detect(filtered,left,right) if not dim else None
        r=result(g,t,f)
        rows.append(dict(j=entry["j"],key=entry["key"],stim=entry["sensor"],
                        sample=int(np.sum(g!=0)),remaining=int(np.sum(filtered!=0)),table=table.meta() if table else None,dim=dim,**r))
        if len(rows)%20==0:
            hits=[x["face"] for x in rows if x["face"]]
            print(len(rows),len(hits),sum(bool(x["side"] and x['side']['back']) for x in hits),flush=True)
    require(files==sources() and len(rows)==80,"number/source changed")
    z=dict(synthetic=True,physical=False,train=True,input=BANK,mode=version,method=method,
            exposure=light,rows=rows,sources=files)
    print("COMMIT",path.stem,store(path,z),"ms",np.percentile([r["ms"] for r in rows],[50,95]).round(2),flush=True)
if __name__=='__main__':trial(*sys.argv[1:])
