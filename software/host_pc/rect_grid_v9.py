"""Offline analysis of the rectifier only. No image labels or scene models.

Existing hardware consumes absolute Q4, step 16. A signed residual Q8 word
at the same address stores source minus output, in units of 1/256 pixel.
Never send a residual grid to an absolute-coordinate firmware.
"""
from workstation_depth_v9 import np,cv2
from functools import lru_cache
from calibration_pack_v9 import generate_compressed_lut,lut_grid_to_pixel_coords_q4
from dataclasses import dataclass


@dataclass(frozen=True)
class Scheme:
    step:int
    frac:int
    residual:bool
    fitted:bool


BASE=Scheme(16,4,False,False)
Q4_FIT=Scheme(16,4,False,True)
Q8_SAME=Scheme(16,8,True,True)
Q8_DENSE=Scheme(8,8,True,True)
OPTIONS={"stock":BASE,"absolute_fit":Q4_FIT,"residual_fit":Q8_SAME,"residual_8":Q8_DENSE}


@lru_cache(maxsize=16)
def projector(n,step):
    """Left pseudoinverse of the 1D linear interpolation matrix.

    Each pixel has at most two nonzero basis functions. Tridiagonal
    normal equations are solved once per dimension. Arbitrary image sizes
    with a single observation in the last cell would be rank deficient.
    """
    if n<step or step not in (8,16) or n%step==1:raise ValueError("unobserved_node")
    i=np.arange(n)
    j=i//step
    u=(i%step)/step
    a=np.zeros((n,(n+step-1)//step+1))
    a[i,j]=1.-u
    a[i,j+1]=u
    p=np.linalg.solve(a.T@a,a.T)
    if not np.isfinite(p).all():raise ValueError("ill_conditioned_lattice")
    p.setflags(write=False)
    return p


def make_grid(x,y,method):
    if x.shape!=y.shape or x.ndim!=2 or not np.isfinite(x).all() or not np.isfinite(y).all():
        raise ValueError("bad_map")
    h,w=x.shape
    if method not in OPTIONS.values():raise ValueError("unknown_coordinates")
    if method==BASE:
        if min(x.min(),y.min())<=-2048 or max(x.max(),y.max())>=2047.9375:
            raise ValueError("coordinate_overflow")
        grid=generate_compressed_lut(x,y)
        if np.any(grid<=-32768) or np.any(grid>=32767):raise ValueError("grid_saturation")
        return grid
    ax=projector(w,method.step)
    ay=projector(h,method.step)
    v,u=np.ogrid[:h,:w]
    scale=1<<method.frac
    def fit(plane,off):
        # Cartesian-product basis. The minimizer is Ay^+ @ map @ (Ax^+).T.
        plane=plane.astype(float)
        if method.residual:plane-=off
        val=np.rint((ay@plane@ax.T)*scale)
        if np.min(val)<-32768 or np.max(val)>32767:raise ValueError("grid_saturation")
        return val.astype("<i2")
    return np.stack([fit(x,u),fit(y,v)],axis=-1)


def expand(grid,shape,method):
    w,h=shape
    s=method.step
    if (grid.dtype!="<i2" or grid.shape!=((h+s-1)//s+1,(w+s-1)//s+1,2)
            or method not in OPTIONS.values()):raise ValueError("grid_size")
    v,u=np.ogrid[:h,:w]
    x,y=u//s,v//s
    r,t=u%s,v%s
    def calc(k,base):
        g=grid[:,:,k].astype("i4")
        d=np.empty((h,w),"i4")
        for i in range(0,h,64):
            sl=slice(i,i+64)
            a,b=y[sl],t[sl]
            row=lambda j:g[j,x]*(s-r)+g[j,x+1]*r
            d[sl]=((s-b)*row(a)+b*row(a+1)+s*s//2)//(s*s)
        if method.residual:d+=base*(1<<method.frac)
        return d
    return calc(0,u),calc(1,v)


def limits(x,y,frac):
    h,w=x.shape
    legal=(x>=0)&(y>=0)&(x<((w-1)<<frac))&(y<((h-1)<<frac))
    if not legal.any():raise ValueError("empty_map")
    d=(y>>frac)-np.arange(h)[:,None]
    return legal,dict(coverage=float(legal.mean()),
                      lookahead=max(0,1+int(d[legal].max())),lookback=max(0,-int(d[legal].min())))


def image(im,grid,method):
    if im.ndim!=2 or im.dtype!="u1":raise ValueError("expected_mono8")
    h,w=im.shape
    x,y=expand(grid,(w,h),method)
    valid,_=limits(x,y,method.frac)
    scale=1<<method.frac
    ix,ax=np.divmod(x[valid],scale)
    iy,ay=np.divmod(y[valid],scale)
    accum=lambda u:im[u,ix].astype("i4")*(scale-ax)+im[u,ix+1].astype("i4")*ax
    out=np.zeros_like(im)
    out[valid]=(accum(iy)*(scale-ay)+accum(iy+1)*ay+(scale*scale)//2)//(scale*scale)
    return out,valid

