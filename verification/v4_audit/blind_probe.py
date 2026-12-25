"""v3 simulation smoke test. GT may be used by renderer and scorer only."""
import sys, os
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'verification/sim_python'))
import honest_blind_benchmark as h
def estimate(left,right,fx,bl,cx,cy):
    raw,med,*_=h.omnistereo_pg200_fixed(left,right,dmax=64,lrc_thresh=1,uniq_margin=4)
    pts,_=h.disparity_q4_to_pointcloud(med,left,fx,fx,cx,cy,bl,z_min_mm=250,z_max_mm=3500)
    p,t,g=h.estimate_blind_metrology_params(pts,fx,bl)
    n,d,_=h.ransac_fit_plane(pts,iters=300,dist_thresh_mm=p,seed=2026)
    return raw,med,h.measure_object_pca_and_volume(pts,n,d,height_min_mm=t,grid_step_mm=g)
def main():
    box=np.array([180.,120.,80.])
    fx,bl=586.,30.
    print('VGA D64 B30 fx586 no offset 180x120x80 yaw28 normal seed2026, v3 med measurement')
    for z,lim in [(500,1),(1000,1.5),(2000,2),(3000,3)]:
        l,r,gt,cx,cy=h.render_blind_pair(z,tuple(box),28,'normal',fx,bl,640,480,2026)
        raw,med,m=estimate(l,r,fx,bl,cx,cy)
        print(z,'mm', end=' ')
        for name,a in [('raw',raw),('med',med)]:
            valid=(a!=65535)&(a>0)
            delta=np.abs(a[valid].astype(float)/16-gt[valid])
            print(name,'coverage/MAE/Bad1%',np.round([100*valid.mean(),delta.mean(),100*(delta>1).mean()],4),end=' ')
        if m is None:
            print('no object FAIL',flush=True)
            continue
        pred=np.array([m[k] for k in ['L_mm','W_mm','H_mm']]+[m['volume_cm3']*1000])
        err=np.abs(pred/np.r_[box,box.prod()]-1)*100
        print('LWHV errors %',np.round(err,3),'PASS' if np.all(err<lim) else 'FAIL',flush=True)
if __name__=='__main__': main()
