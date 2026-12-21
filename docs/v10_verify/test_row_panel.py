"""Exercise the row-only viewer and its cross-check on generated test rasters."""
from test_signal_panel import seed_frame
from row_station import (RowPanel,Display,cv2,np,ROOT,sys,Y,X,DW,DH,reg,observe,optical,summarize)
from test_row_input import profile

def test(export=False):
    coeff=[1.33,-.84,-1.2]
    p,blob,key=profile(coeff)
    f=seed_frame()
    f.update(cfg_epoch=p.epoch,generation=0,left=f["raw_left"].copy(),
             right=reg.chart_inverse(f["raw_right"],coeff)[0],seconds=5.)
    f["left"][-1,:]=0
    f["left"][:,-1]=0
    f["certificate"].update(skew_lines=-.055,tick=8732456,dt_cyc=-103)
    copy={k:a.copy() for k,a in f.items() if isinstance(a,np.ndarray)}
    ui=Display(p.epoch)
    ui.item=f
    ui.expiry="visible"
    panel=ui.panel
    for wrong in (dict(calib_id=1),dict(cfg_epoch=1),dict(flags=12),dict(frac=4)):
        try:panel.draw(dict(f,**wrong),(0,0),0,0)
        except ValueError:pass
        else:raise AssertionError(wrong)
    for i in range(5):
        panel.key(49+i)
        panel.uv=(562,443)
        assert panel.mode==i
        output,cov=panel.draw(f,(29.7,28.8),10022,24)
        if export and i in (0,4):
            assert cv2.imwrite(str(ROOT/".sim_out/v10"/("synthetic_row_panel_"+str(i)+".png")),output)
        assert cov>75 if i==0 else (cov>90 if i==1 else not cov)
        assert output.shape==(744,1280,3) and panel.counts["mode"]==i
        for action in (82,71,67,82):
            ui.key(action)
            ui.click(cv2.EVENT_LBUTTONDOWN,X+DW-1,Y+DH-1,None,None)
            t,c=panel.draw(f,(29.7,28.8),10022,24)
            assert cov==c and t.shape==output.shape and 0<=panel.uv[1]<480
    assert all(np.array_equal(f[k],v) for k,v in copy.items())
    panel.key(68)
    assert panel.mode==0
    a=observe(f)
    b=optical(f,np.array(coeff))
    m=summarize([a],[b])
    assert m["photometry"]["cc_errors"]==1 and m["alignment"]["n"]==1
    print("PASS five views, locked epoch, unchanged pixels, click bands, observations")
if __name__=="__main__":test(sys.argv[1:]==["--synthetic"])
