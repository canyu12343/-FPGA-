"""Analytic lid and missing-data tests. Never connects to a camera."""
from hallway_replay import np,require
from geometry_v11 import field_rim as rim


def scene(yaw=0.):
    cam=dict(fx=600.,fy=600.,cx=320.,cy=240.,baseline_mm=30.,d_cx=.25)
    t=np.deg2rad(30.)
    n=np.array([0.,-np.cos(t),-np.sin(t)])
    az=np.deg2rad(yaw)
    w=np.cos(az)*np.array([0.,-np.sin(t),np.cos(t)])+np.sin(az)*np.array([1.,0.,0.])
    u=np.cross(w,n)
    center=np.array([0.,-np.sin(t),np.cos(t)])*420.-175.*n
    P=center-u*83.
    Q=center+u*83.
    y,x=np.ogrid[:480,:640]
    normal=n[1]*(y-240.)/600.+n[2]
    z=-175./normal
    depth=z*(w[0]*(x-320.)/600.+w[1]*(y-240.)/600.+w[2])-center@w
    d=np.broadcast_to(18000./z,depth.shape)
    def frames(edge=140.,style="valid"):
        outside=depth>edge
        samples=d.copy()
        samples[outside]*=2.0 if style=="foreground" else .5
        q=np.clip(np.rint((samples+.25)*64),0,6144).astype("<u2")
        c=np.full(q.shape,194,"u1")
        if style=="invalid":c[outside]=0
        if style=="empty":c.fill(0)
        if style=="low_conf":c.fill(2)
        return [dict(conf=c,disp_q=q)]*8
    return frames,(cam,[(44.,.91,.94),(140.,.39,.69)],P,Q,w,n)


def must_reject(f,args):
    try:rim.choose(f,*args)
    except ValueError:return
    raise AssertionError("unsupported transition")


def test():
    for az in (0.,-24.,26.):
        samples,args=scene(az)
        idx,rec=rim.choose(samples(),*args)
        require(idx==1 and rec["strongest_mm"]!=rec["selected_mm"],"printed stripe")
        must_reject(samples(280.),args)
        for kind in ("invalid","empty","foreground","low_conf"):must_reject(samples(style=kind),args)
        must_reject(samples()[:4]+samples(280.)[4:],args)
        must_reject(samples()[:7],args)
        cam,peaks,P,Q,w,n=args
        must_reject(samples(),(cam,peaks,P,Q,w,-n))
    print("PASS printed stripe, yaw, continued lid, missing depth, blocking foreground, temporal disagreement")

if __name__=="__main__":test()
