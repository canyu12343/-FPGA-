"""Development-only metamorphic test: place a far wall in upper missing returns."""
from evaluate import *
with (OUT/"wall_dev.jsonl").open("x") as log:
    for i in (0,4,8,11,16):
        d=load_mosd_pcd(EXT/"mOSD/learn"/f"learn{i}.pcd")
        z=d["z"]*1000
        ok=np.isfinite(z)&(z>0)
        y,x=np.nonzero(ok)
        def intr(coord,a):
            return np.polyfit((1000*d[coord][ok]/z[ok])[::13],a[::13],1)
        fx,cx=intr("x",x)
        fy,cy=intr("y",y)
        fb=fx*30.4
        rays=pm.rays_for(z.shape,fx,fy,cx,cy)
        wall=(~ok)&(np.indices(z.shape)[0]<z.shape[0]*.42)
        for name,solver in (("old",pm),("new",live)):
            def fit(depth,valid):
                return solver.select_support_plane(rays,np.divide(fb,depth,out=np.zeros_like(depth),where=valid),
                                                  valid,valid.astype(float),fb)
            a=fit(z,ok)
            b=fit(np.where(wall,3500.,z),ok|wall)
            row=dict(scene=i,version=name,added=int(wall.sum()),drift_deg=angle(a["n"],b["n"]),
                     noise_ratio=float(b["noise"]/a["noise"]))
            print(json.dumps(row),file=log,flush=True)
            print(row)

