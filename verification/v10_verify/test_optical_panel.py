"""Only the generated rasters in the engineering fixture enter these UI checks."""
from optical_station_v10 import Screen,Memory,cv2,np,ROOT,sys,fingerprint
from confidence_charts_v10 import records
from test_signal_panel import seed_frame
from geometry_v10 import optical_panel as p
import time

def demo(cache,show=False):
    x,y,dw,dh=p.X,p.Y,p.DW,p.DH
    proof=fingerprint()
    screen=Screen(89,0)
    v=screen.panel
    f=seed_frame()
    f.update(generation=0,frame_id=0xffffffff,crc32=50,cfg_epoch=89,seconds=45.)
    f["certificate"].update(tick=0xffff0011,skew_lines=-.055,loc_error=False)
    _,_,(a,b,q,c)=next(records(cache,seeds=(261,)))
    f.update(raw_left=a,raw_right=b,left=a,right=b,disp_q=q,conf=c)
    original=[g.copy() for g in (a,b,q,c)]
    draw=lambda z:v.draw(z,(29.94,29.92),362,0)
    for wrong in (dict(calib_id=1),dict(cfg_epoch=1),dict(flags=12),dict(frac=4),dict(right=b[::2])):
        try:draw(dict(f,**wrong))
        except ValueError:pass
        else:raise AssertionError(wrong)
    pic,cov=draw(f)
    assert pic.shape==(744,1280,3) and cov>70
    if show:assert cv2.imwrite(str(ROOT/".sim_out/v10/synthetic_optical_UI.png"),pic)
    def tick(z,n=1,delay=.033):
        return dict(z,frame_id=(z["frame_id"]+n)&0xffffffff,seconds=z["seconds"]+delay,crc32=z["crc32"]+1,
                 certificate=dict(z["certificate"],tick=(z["certificate"]["tick"]+n*899517)&0xffffffff))
    def pixels(image,mask,q):
        crop=image[y:y+dh,x:x+dw]
        valid=cv2.resize(mask.astype("u1"),(dw,dh),interpolation=cv2.INTER_NEAREST_EXACT).astype(bool)
        src=cv2.resize(q,(dw,dh),interpolation=cv2.INTER_NEAREST_EXACT)
        assert np.array_equal(crop[valid],v.lut[src[valid]])
        assert np.all(np.ptp(crop[~valid],axis=1)==0)
    pixels(pic,v.filter.use,q)
    assert v.key(70)
    assert v.check==1 and draw(f)[1]==0
    z=tick(f)
    image,next_cov=draw(z)
    assert v.filter.when and next_cov==cov
    pixels(image,v.filter.keep,q)
    assert np.array_equal(draw(z)[0],image)
    change=q.copy()
    change[50:151,110:161]=65535
    t=dict(tick(z),disp_q=change)
    image,next_cov=draw(t)
    assert v.filter.when and next_cov<cov and not v.filter.keep[50:151,110:161].any()
    pixels(image,v.filter.keep,change)
    assert draw(tick(t,2))[1]==0 and not v.filter.when
    assert draw(tick(tick(t,2),delay=.12))[1]==0 and not v.filter.when
    assert draw(dict(tick(tick(tick(t,2),delay=.12)),generation=1))[1]==0 and not v.filter.when
    assert v.key(102) and v.check==2 and draw(z)[1]>60
    assert v.key(70) and v.check==0
    screen.item=z
    screen.expiry="visible"
    for k in range(5):
        assert v.key(49+k) and v.mode==k
        screen.click(cv2.EVENT_LBUTTONDOWN,x+dw-1,y+dh-1,None,None)
        assert v.uv[0]==639 and v.uv[1] in (479,359)
        for key in (82,71,67,82,71):
            assert v.key(key)
            pic,val=draw(z)
            assert pic.shape==(744,1280,3)
        if not k:assert val==cov
    assert all(np.array_equal(u,r) for u,r in zip(original,(a,b,q,c)))
    assert v.key(70) and v.check==1 and v.mode==0 and draw(z)[1]==0
    sink=Memory()
    sink.shown(f);sink.shown(f);sink.shown(z);sink.shown(None)
    assert sink.rendered==2 and len(sink.rows)==0
    print("PASS",round(cov,3),"5 views, 3 filters, fresh-only pixels, gap/reset, redraw, wrap and cursor",proof["panel"])
if __name__=="__main__":demo(sys.argv[1],"--preview" in sys.argv)
