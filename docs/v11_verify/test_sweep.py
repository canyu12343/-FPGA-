"""Block algebra, independent provenance and withdrawal tests. No real camera."""
from sweep_predict import (sweep,source,restore,folder,get,np,require,cv2,start,m,
                            table_native,native)
from collections import Counter


def refuse(fn,*args):
    try:fn(*args)
    except m.NUMERIC as e:return str(e)
    raise AssertionError("unexpected admission")


def algebra():
    rng=np.random.default_rng(92027)
    for n in (2,3,6,16,24):
        for repeat in range(8):
            H=np.zeros((3+3*n,)*2)
            g=np.zeros(len(H))
            items=[]
            for i in range(n):
                J=rng.standard_normal((31,6))
                target=rng.standard_normal(len(J))
                pose=rng.standard_normal(6)
                a,b=J.T@J,J.T@(target-J@pose)
                r=sweep.reduce(a,b,pose[3:])
                idx=np.r_[3*i:3*i+3,3*n:3*n+3]
                H[np.ix_(idx,idx)]+=a
                g[idx]+=J.T@target
                items.append(dict(p=pose,factors=dict(edges=r,schur=r)))
            x=np.linalg.solve(H,g)
            dims=sweep.combine(items,"schur")
            require(np.allclose(dims,x[-3:],atol=1.e-9,rtol=0.),"dense shape")
            for i,v in enumerate(items):
                y=sweep.lift(v,dims,"schur")
                require(np.allclose(y[:3],x[3*i:3*i+3],atol=1.e-9,rtol=0.),"dense pose")
    refuse(sweep.reduce,np.zeros((6,6)),np.zeros(6),np.zeros(3))
    refuse(sweep.combine,items[:1],"edges")
    print("PASS dense vs eliminated pose 40 systems and singular cases")


def replay():
    root=folder("Move1")
    geom,_,short=source(root)
    g=root/"group_00"
    seq=[restore(g,r,geom) for r in get(g/"summary.json")["frames"]]
    a=get(g/"handling_A.json")
    seed=a["views"][0]["values"]["bench"]["box"]
    rows=a["tracks"]["bench_velocity_retry"]["rows"]
    first=start(geom,seq,short,seed,True)
    f=seq[2]
    q=rows[0]
    view=first.append(f,q)
    refuse(first.solve,view,"median")
    second=first.append(seq[3],rows[1])
    refuse(first.solve,view,"schur")
    count=0
    for k in sweep.METHODS:
        item=first.solve(second,k)
        require(item["frame"]==m.identity(seq[3]) and item["source_frame"]==m.identity(seq[1]) and
                item["pooled"] and not item["independent"] and item["depth_proof"]["cells"]>=4 and
                item["samples"]==2 and item["since"]==m.identity(seq[2]),"source")
        count+=1
    first.clear()
    refuse(first.solve,second,"schur")
    require(not first.records,"invalidated")
    change=Counter()
    cleared=dict(f["certificate"],loc_error=True)
    for test,v in (
        (dict(f,frame_id=seq[1]["frame_id"]),q),(dict(f,generation=f["generation"]+1),q),
        (dict(f,crc32=f["crc32"]^1),q),(dict(f,left=f["left"].copy()),q),
        (seq[3],q),(dict(f,certificate=cleared),q),(f,dict(q,frame=q["source_frame"])),
        (f,dict(q,source_frame=q["frame"])),(f,dict(q,inherited_dimensions=True)),
        (f,dict(q,pooled=True)),(f,dict(q,accuracy_verified=True)),
        (f,dict(q,depth_proof=dict(cells=3))),(f,dict(q,box=None))):
        fresh=sweep.Window(geom,first.frame,m.identity(seq[1]),first.fixed)
        change[refuse(fresh.append,test,v)]+=1
        require(fresh.failed and refuse(fresh.append,f,q)=="lost","resumed after failure")
    print("PASS",count,"methods, withdrawal:",dict(change))


if __name__=="__main__":
    algebra()
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach(),"kernels")
    replay()
