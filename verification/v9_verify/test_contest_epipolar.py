"""Analytic targets for the checker measurement tool. Never used by live acquisition."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from contest_epipolar_v9 import np,cv2,compare,corner_grid,align,axes,ensemble


def target(dx,dy):
    y,x=np.indices((480,640),dtype="f")
    cell=35
    u,v=(x-145+dx)//cell,(y-117+dy)//cell
    raster=np.where((u>=0)&(u<10)&(v>=0)&(v<7),30+((u+v)%2)*200,203).astype("u1")
    return cv2.GaussianBlur(raster,(5,5),.85)


def main():
    g=target(0,0)
    frame=dict(calib_id=123,frame_id=1,certificate=dict(tick=47),crc32=213,
               raw_left=g,raw_right=target(32,5),left=g,right=target(33,1))
    result=compare(frame)
    assert result["eligible"],result
    assert abs(result["raw"]["bias_px"]-5)<.10 and abs(result["rectified"]["median_d_px"]-33)<.10
    assert abs(result["rectified"]["bias_px"]-1)<.10 and result["raw"]["over_one_px"]==54
    zero=compare(dict(frame,frame_id=2,calib_id=0))
    assert zero["reason"]=="identity_grid" and not zero["eligible"]
    bad=compare(dict(frame,frame_id=3,right=np.zeros_like(g)))
    assert not bad["eligible"] and "not_found" in bad["reason"]
    swapped=compare(dict(frame,left=frame["right"],right=frame["left"]))
    assert swapped["reason"]=="eye_order_or_search_range"
    a=corner_grid(g)
    assert np.allclose(align(a[::-1,::-1],axes(a)),a)
    try:align(a[:,::-1],axes(a))
    except ValueError:pass
    else:raise AssertionError("mirrored indexing")
    st=ensemble([result,zero,bad,swapped])
    assert st["attempts"]==4 and st["usable"]==1 and st["rectified"]["count"]==54
    try:ensemble([result,result])
    except ValueError:pass
    else:raise AssertionError("duplicate view")
    print("PASS synthetic grid, 54/54 corners. signed raw / rectified (px)",st["raw"]["bias_px"],st["rectified"]["bias_px"])
    print("PASS identity, missing pattern, reversed eyes, 180-degree indexing, mirror, duplicate")

if __name__=="__main__":main()
