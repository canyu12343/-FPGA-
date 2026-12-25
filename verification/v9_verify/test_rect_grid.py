"""Signed rounding, borders, exclusions and identity for offline grid variants."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from rect_grid_v9 import *


def test():
    for w,h in ((64,48),(160,120),(96,54),(79,45)):
        y,x=np.indices((h,w),"f")
        for method in OPTIONS.values():
            a=make_grid(x,y,method)
            if method.residual:assert not np.any(a)
            ix,iy=expand(a,(w,h),method)
            z=1<<method.frac
            assert np.array_equal(ix,x*z) and np.array_equal(iy,y*z)
            im=((x+3*y)%256).astype("u1")
            out,mask=image(im,a,method)
            assert mask.sum()==(w-1)*(h-1) and not mask[-1].any() and not mask[:,-1].any()
            assert np.array_equal(im[mask],out[mask]) and not np.any(out[~mask])
            a=make_grid(x+.375-y/32.,y-.625+x/32.,method)
            ix,iy=expand(a,(w,h),method)
            if method.frac==4:
                u,v=lut_grid_to_pixel_coords_q4(a,w,h)
                assert np.array_equal(ix,u) and np.array_equal(iy,v)
            else:
                assert np.array_equal(ix,(x+.375-y/32.)*z)
                assert np.array_equal(iy,(y-.625+x/32.)*z)
            # Dense check of independently selected signed grid samples.
            k=method.step
            a=np.random.default_rng(252).integers(-32767,32768,a.shape,dtype=np.int16)
            ix,iy=expand(a,(w,h),method)
            for j in range(0,h,3):
                for i in range(0,w,4):
                    r,s=i%k,j%k
                    g=a[j//k:j//k+2,i//k:i//k+2].astype(int)
                    b=(g[0,0]*(k-s)*(k-r)+g[0,1]*(k-s)*r+g[1,0]*s*(k-r)+g[1,1]*r*s+k*k//2)//(k*k)
                    if method.residual:b+=np.array([i,j])*z
                    assert (ix[j,i],iy[j,i])==tuple(b)
    for dx in (-128.1,128.,float("nan")):
        try:make_grid(x+dx,y,Q8_SAME)
        except ValueError:continue
        raise AssertionError("unsafe residual")
    print("PASS signed rectifier grids, negative displacements, full scale, borders, Q4 compatibility")


if __name__=="__main__":test()
