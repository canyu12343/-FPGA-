"""Single-scene sensitivity check. No benchmark outputs are modified."""
import numpy as np
from probe import bench
from workstation_3d import disparity_q4_to_pointcloud, ransac_fit_plane, measure_object_pca_and_volume
from stereo_golden import omnistereo_pg200_fixed
for dims in [(130,85,60),(380,250,180)]:
    l,r,gt,off,fx,cx,cy,b,_=bench.render_physical_stereo_box(
        3000,dims,41,"normal",fx=900,baseline_mm=30,seed=3102)
    assert off==0
    raw,med,fill,*_=omnistereo_pg200_fixed(l,r,dmax=64)
    for name,q in [('raw',raw),('med',med),('fill',fill)]:
        ok=(q>0)&(q<65535)
        pts,_=disparity_q4_to_pointcloud(q,l,fx,fx,cx,cy,b,z_max_mm=3800,stride=2)
        n,d,frac=ransac_fit_plane(pts,iters=180,dist_thresh_mm=7.5)
        m=measure_object_pca_and_volume(pts,n,d,grid_step_mm=4)
        est=None if m is None else np.array([m[k] for k in ('L_mm','W_mm','H_mm')])
        print(dims,name, "valid%, MAE px, plane inlier%",np.round([100*ok.mean(),np.abs(q[ok]/16-gt[ok]).mean(),100*frac],4),
              "estimated",None if est is None else est.round(2),"err%",None if est is None else (100*abs(est/dims-1)).round(2))
