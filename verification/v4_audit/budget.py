"""Reproduce analytical budgets and a synthetic grid experiment. Optional calibrated dense maps via NPZ."""
import sys
from pathlib import Path
from math import ceil, sqrt
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'verification/sim_python'))
from calib_and_lut import generate_compressed_lut,lut_grid_to_pixel_coords_q4
def grid(X,Y,s,F,exact=None):
    h,w=X.shape
    if exact is None:
        g=generate_compressed_lut(X*2**(F-4),Y*2**(F-4),s) if F==4 else None
        if g is None: raise ValueError('use exact nodes for Q6')
    else:
        y,x=np.mgrid[0:h+s:s,0:w+s:s]
        g=np.rint(np.stack(exact(x,y),axis=2)*2**F).astype('int64')
    y,x=np.indices(X.shape)
    v,u=y//s,x//s
    a,b=x%s,y%s
    z=sum((g[v+j,u+i].astype('int64')*((a if i else s-a)*(b if j else s-b))[...,None]) for i in (0,1) for j in (0,1))
    out=(z+s*s//2)//(s*s)
    if F==4 and s==16:
        assert np.array_equal(out,np.stack(lut_grid_to_pixel_coords_q4(g,w,h),axis=2))
    e=out/2**F-np.stack([X,Y],axis=2)
    print('S,F',s,F,'max|x|,max|y|,p99 L2,max L2',*np.round([*(np.abs(e).max(axis=(0,1))),*np.percentile(np.linalg.norm(e,axis=2),[99,100])],6))
def bench(w,h,f):
    def distort(x,y):
        a=(x-(w-1)*.5)/f
        b=(y-(h-1)*.5)/f
        r=a*a+b*b
        k=-.25*r+.07*r*r
        return x+f*(a*k+.002*a*b-.001*(r+2*a*a)),y+f*(b*k+.001*(r+2*b*b)-.002*a*b)
    y,x=np.indices((h,w))
    print('identity v3')
    grid(x,y,16,4)
    for s in (16,8):
        for F in (4,6):
            grid(*distort(x,y),s,F,None if F==4 else distort)
for w,h,r in [(640,480,30),(640,480,60),(960,540,30),(1280,720,30)]:
    f=w*586/640
    def rate(planes):
        return 8*h*r*sum(w*i+90*ceil(w*i/1280) for i in planes)/1e6
    print(w,h,r,'f',f,'d .25/.4/.5/3',*[round(f*30/z,4) for z in (250,400,500,3000)],
        'Mbps gray+16/rgb565+16/rgb888+16/4gray+16',*[round(rate(p),4) for p in [[1,2],[2,2],[3,2],[1,1,1,1,2]]])
    for d in (64,96,128):
        print(d,'Zmin mm, Mcand/s, major DRM36 lower bounds before/after, grid-independent',
              round(f*30/(d-1),2),w*h*r*d/1e6,*[round(w*(i*d+j)/36864,2) for i,j in [(48,16),(32,8)]])
    if r==30: bench(w,h,f)
for z in (250,400,500,1000,2000,3000):
    slope=z*z/17580
    print(z,'slope, Q4/Q6 RMS, px scale',*[round(i,5) for i in (slope,slope/16/sqrt(12),slope/64/sqrt(12),z/586)])
for scale in (8,32):
    count=0
    for g in range(1,536):
        for a in range(g+1):
            u=scale*a+g//2
            mag=0
            for j in range(scale.bit_length()-1,-1,-1):
                if u>=g<<j:
                    u-=g<<j
                    mag|=1<<j
            assert mag==(2*scale*a+g)//(2*g)
            count+=1
    print('scale',scale,'checks',count,'PASS')
if len(sys.argv)>1:
    maps=np.load(sys.argv[1],allow_pickle=False)
    for eye in ('l','r'):
        for s in (16,8): grid(maps['mapx_'+eye],maps['mapy_'+eye],s,4)

