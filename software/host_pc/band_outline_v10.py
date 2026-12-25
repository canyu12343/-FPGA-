"""Second look with spatially checked stereo registration. No range hints."""
from silhouette_seed_v10 import (check_planes,support,pair_seed,dimensions,need,scene_dict,bounds,
                                 np,FAIL,unpack)
from desk_band_v10 import register
from relief_pair_v10 import diagnostics
from edge_profile_v10 import refine
from local_radiance_v10 import fit

def trial(images,q,c,cam,loc):
    check_planes(images,q,c)
    plane,noise,count=support(q,c,cam)
    pair=pair_seed(images,q,c,plane,noise,loc)
    p,info=dimensions(pair,plane)
    need(info["rms_px"]<3.,"weak_tangents")
    t,desk=register(images,q,c,plane,p,noise)
    need(abs(desk["shift_y_px"])<.5,"excessive_shear")
    new,stats=dimensions(pair,t,desk["shift_y_px"])
    need(stats["rms_px"]<3.,"unstable_tangents")
    return dict(initial_table=scene_dict(plane),table=scene_dict(t),raw=p.tolist(),
                start=new.tolist(),sigma=noise,desk=desk,samples=count,fit=stats,
                polarity=int(pair[0]["polarity"]),boxes=[bounds(g["path"]).tolist() for g in pair])

def evaluate(images,q,c,proposal,stages=("start","outer","profile")):
    out=dict(seed=proposal,poses={})
    for method in stages:
        try:
            if method=="start":p=np.array(proposal["start"])
            elif method=="outer":
                p,out["outer_fit"]=refine(images,proposal,False)
            elif method=="profile":
                p,out["profile_fit"]=fit(images,proposal)
            else:raise ValueError("unsupported_method")
            out["poses"][method]=p.tolist()
            out[method]=diagnostics(images,q,c,proposal,p)
        except FAIL as e:out[method]=dict(reason=str(e) or type(e).__name__)
    return out
