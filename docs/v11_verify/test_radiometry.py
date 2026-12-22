"""Independent numerical oracle for the native likelihood on analytic exposures only."""
from entry_predict import (plane,get,acquire,restore,np,m,require,time,cv2,native,table_native)
from geometry_v11 import radiometry as rad,bench_solid as solid
from geometry_v10 import desk_lines,empty_fit
from panel_pose_v9 import integral
from rigid_kernels_v9 import project_jacobian


def relative(a,b):
    return float(np.max(abs(a-b)/(1.+abs(b))))


def compare_coverage(native_eye,v,scene,eye):
    uv,J=project_jacobian(v[:6],*scene,eye)
    points=native_eye.points
    polygons=native_eye.faces
    z=rad.cover(points,uv,J,polygons,v[6])
    expected=[]
    for order in polygons:
        a,g=integral(points[:,:2],uv[order],J[order],v[6])
        expected.append(np.column_stack((a,g)))
    hull=cv2.convexHull(uv.astype("f"),clockwise=False,returnPoints=False).ravel()
    a,g=empty_fit.removed(points[:,:2],uv[hull],J[hull],v[6],points[:,2],points[:,3:])
    expected.append(np.column_stack((a,g)))
    exact=np.stack(expected,axis=1)
    return z.size,relative(z,exact)


def trials():
    root,geom,_=acquire("Move1")
    for k in range(8):
        folder=root/("group_%02d"%k)
        seq=get(folder/"summary.json")["frames"]
        blank,view=[restore(folder,row,geom) for row in seq[:2]]
        data=m.planes(view)
        x=m.planes(blank)
        setup=plane.Setup(m.camera(geom),tuple(a.astype("f") for a in x[:2]),*x[2:])
        yield setup,data


def main():
    require(rad.attach() and native.attach() and table_native.attach(),"native")
    cv2.setNumThreads(1)
    pixels=0
    worst=0.
    delta=np.zeros(4)
    times=[]
    rng=np.random.default_rng(9135)
    passed=0
    compared=0
    for k,(setup,data) in enumerate(trials()):
        job=solid.analysis(setup,data,"envelope")
        checks,rec,p,sc,obs=job
        eyes=solid.patches(data,checks,rec,p,sc)
        for e,o in enumerate(eyes):
            u=rad.Strips(o)
            for blur in (.41,.89,1.3,1.89):
                v=np.r_[p,blur]
                v[:2]+=rng.normal(0,.1,2)
                count,d=compare_coverage(u,v,sc,e)
                pixels+=count
                worst=max(worst,d)
                require(d<1.e-7,("coverage",k,e,blur,d))
                def once(fn,*args):
                    try:return fn(*args)
                    except m.NUMERIC as exc:return str(exc)
                a=once(desk_lines.lines,o,v,sc,e)
                b=once(u.lines,v,sc,e)
                if isinstance(a,str) or isinstance(b,str):
                    require(a==b,("exception",a if isinstance(a,str) else "ok",
                            b if isinstance(b,str) else "ok"))
                    continue
                compared+=1
                diff=np.array([relative(np.asarray(b[key]),np.asarray(a[key])) for key in ("loss","g","H","S")])
                delta=np.maximum(diff,delta)
                require(diff.max()<1.e-5,("likelihood",k,e,blur,diff))
        values=[]
        t=[]
        for native_mode in ((True,False) if k%2 else (False,True)):
            t0=time.perf_counter()
            pred,stats=solid.solve(data,job,native=native_mode)
            t.append((time.perf_counter()-t0)*1.e3)
            values.append((pred,stats))
        if k%2:t=t[::-1]
        times.append(t)
        (a,s),(b,r)=values
        require(s["converged"]==r["converged"] and np.max(abs(a-b))<.0001 and
            abs(s["blur"]-r["blur"])<1.e-5,("final_fit",k,s["converged"],r["converged"],a-b))
        passed+=int(s["converged"])
        print("checked",k,pixels,worst,delta,"converged",s["converged"],np.around(t,2).tolist(),flush=True)
    print("PASS",pixels,worst,compared,delta,passed,"median ref/compiled ms",np.median(times,axis=0))


if __name__=="__main__":main()
