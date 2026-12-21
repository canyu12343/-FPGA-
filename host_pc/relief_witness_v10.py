"""Second, independent test of the support-plane null on both Q6 and luminance.

Use the spatially validated plane and its *two* measured registration
uncertainties. Each trial uses the same set of support pixels under flat and
raised hypotheses. Brightness offsets never contribute to depth coordinates.
"""
from parallax_field_v9 import grid,take,field,measured
from silhouette_seed_v10 import np,unpack,FAIL,need

def compare(samples,record,p,blur=1.):
    l,r,q,c=samples
    t=unpack(record["table"])
    w=record["desk"]
    sx,sy=w["sigma_px"],w["shift_sigma_px"]
    need(w["reserve_support"]>.70 and abs(w["shift_y_px"])<.5,"weak_table_check")
    require_shape=grid(p,t,q.shape,.5)
    sites=take(require_shape,float(np.clip(blur,.65,1.4)),t,q.shape,w["shift_y_px"])
    optical=field((l,r),sites,w["shift_y_px"],(sx,sy))
    obs=grid(p,t,q.shape,0.)
    raw=measured(q,c,obs,t[-1][-1],record["sigma"],sx)
    return dict(optical=optical,raw=raw)

