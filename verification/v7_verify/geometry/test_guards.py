"""No held input access. Test malformed packets and degenerate footprints."""
import site,sys
from pathlib import Path
import numpy as np
from unittest.mock import patch
sys.path.append(site.getusersitepackages())
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/"software/host_pc"))
import metrology_v7 as g

cam=dict(fx=600,fy=600,cx=320,cy=240,baseline_mm=30.4)
shape=(480,640)
l=np.zeros(shape,np.uint8)
q=np.full(shape,20*64,np.uint16)
for kw in ({"prior":[0]*3},{"prior":[1,2,np.nan]},{"conf_u8":np.ones((1,2),np.uint8)}):
    try:g.measure_box_v7(l,l,q,**cam,**kw)
    except ValueError:pass
    else:raise AssertionError("malformed input accepted")
for code in (0,65535):
    result=g.measure_box_v7(l,l,np.full_like(q,code),**cam)
    assert not result["valid"] and not result["publishable"]
# Simulate a previously accepted top whose support is empty after the
# parallel-plane refinement. It must return a diagnostic instead of throwing.
mask=np.zeros(shape,bool)
mask[120:230,215:400]=True
h=np.where(mask,60.,0.)
n=np.array([0.,-.6,-.8])
model=dict(n=n,d=700.,noise=.04)
obj=dict(valid=True,n=n,d=700.,height=60.,h_map=h,mask=np.zeros_like(mask),sig_noise=2.)
with patch.object(g.original,"select_support_plane",return_value=model), \
     patch.object(g.original,"classify_surface_points",return_value=(h,mask)), \
     patch.object(g.v6,"fit_parallel_planes",return_value=obj):
    result=g.measure_box_v7(l,l,q,**cam,refine=False)
    assert result["reject_reason"]=="empty_footprint",result
print("PASS empty footprint, missing/invalid depth, prior and geometry metadata")

