"""Diagnostic only: bypass matching. Never count these oracle inputs as measured accuracy."""
from blind_probe import h,np
def main():
    box=np.array([180.,120.,80.])
    truth=np.r_[box,box.prod()]
    print('oracle disparity => default Q4-unit projector (float input), v3 plane + measurement')
    for z in [500,1000,2000,3000]:
        left,_,gt,cx,cy=h.render_blind_pair(z,tuple(box),28,'normal',586,30,640,480,2026)
        for frac in [4,6,None]:
            d=gt if frac is None else np.rint(gt*(2**frac))/(2**frac)
            pts,_=h.disparity_q4_to_pointcloud(d*16,left,586,586,cx,cy,30,z_min_mm=250,z_max_mm=3500)
            p,t,g=h.estimate_blind_metrology_params(pts,586,30)
            n,b,_=h.ransac_fit_plane(pts,iters=300,dist_thresh_mm=p,seed=2026)
            m=h.measure_object_pca_and_volume(pts,n,b,height_min_mm=t,grid_step_mm=g)
            pred=None if m is None else np.array([m[k] for k in ['L_mm','W_mm','H_mm']]+[m['volume_cm3']*1000])
            print(z,'frac',frac,'thresholds',np.round([p,t,g],2),'LWHV errors %',None if pred is None else np.round(np.abs(pred/truth-1)*100,3),flush=True)
if __name__=='__main__':main()
