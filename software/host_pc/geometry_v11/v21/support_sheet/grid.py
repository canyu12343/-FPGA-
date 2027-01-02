"""Estimate the intersections of checker stripes from native pixel integrals."""
import cv2
import numpy as np
from ...panels import need


def _scan(im, layout, axis):
    # At every boundary, sample near the centres of intersecting squares.
    # Round the along-line coordinate only. Predict its intersection with
    # the line again before reading a five-pixel transverse intensity strip.
    count, across = ((9,7) if axis==0 else (6,10))
    line = np.arange(count)-(count-1.)*.5
    chunks = np.arange(across)-(across-1.)*.5
    x,y = np.meshgrid(line,(chunks[:,None]+np.array([-.20,0.,.20])).ravel(),indexing='ij')
    xy = np.stack((x,y) if axis==0 else (y,x),axis=-1)
    uv = cv2.perspectiveTransform(xy,layout)[:,:,(axis,1-axis)]
    slope = (uv[:,-1,0]-uv[:,0,0])/(uv[:,-1,1]-uv[:,0,1])
    need(np.isfinite(slope).all() and np.max(np.abs(slope))<2.,'skewed_grid')
    v = np.rint(uv[:,:,1]).astype(np.intp)
    expected = uv[:,:,0]+(v-uv[:,:,1])*slope[:,None]
    mid = np.rint(expected).astype(np.intp)
    samples = mid[:,:,None]+np.arange(-2,3)
    image = im if axis==0 else im.T
    need(samples.min()>=0 and samples.max()<image.shape[1] and
         v.min()>=0 and v.max()<image.shape[0],'partial_strip')
    gray = image[v[:,:,None],samples].astype(float)
    left = gray[:,:,0]
    gap = gray[:,:,-1]-left
    signed = np.sign(gap)*np.repeat((-1.)**np.arange(across),3)
    # Under a locally linear sensor response, integral of a blurred step
    # is unchanged by a symmetric point-spread function on a flat plateau.
    loc = mid + 2.5 - np.sum(gray-left[:,:,None],axis=-1)/np.where(abs(gap)>0.,gap,1.)
    usable = ((abs(gap)>=40.) & (abs(loc-expected)<1.1) &
              (signed==np.sign(signed.sum(1))[:,None]))
    usable[:,1:] &= np.diff(v,axis=1)!=0
    coefficients = []
    for i,take in enumerate(usable):
        z,target = v[i,take],loc[i,take]
        need(len(z)>=6 and np.ptp(z)>.55*np.ptp(v[i]),'partial_grid_line')
        center = float(np.mean(z))
        design = np.c_[z-center,np.ones(len(z))]
        w = np.ones(len(z))
        for _ in range(4):
            weighted = design.T*w
            a,b = np.linalg.solve(weighted@design,weighted@target)
            err = a*(z-center)+b-target
            w = 1./(1.+(err/.12)**2)
        need(np.percentile(abs(err),75)<.22,'curved_grid')
        coefficients.append([1.,-a,a*center-b] if axis==0 else [-a,1.,a*center-b])
    return np.array(coefficients)


def refine(image, coarse):
    """Estimate straight lines independently. No corner labels or stereo data."""
    cols,rows = np.meshgrid(np.arange(-4,5),np.arange(-2.5,3.))
    base = np.column_stack([cols.ravel(),rows.ravel()]).astype(float)
    H,_ = cv2.findHomography(base,coarse,0)
    need(H is not None and np.isfinite(H).all(),'missing_grid')
    vertical,horizontal = (_scan(image,H,i) for i in (0,1))
    uvw = np.cross(horizontal[:,None,:],vertical[None,:,:]).reshape(54,3)
    need(np.min(abs(uvw[:,2]))>1.e-6,'parallel_grid_axes')
    result = uvw[:,:2]/uvw[:,2,None]
    need(np.max(np.linalg.norm(result-coarse,axis=1))<1.5,'unconfirmed_intersections')
    return np.ascontiguousarray(result)


def localize(image):
    """Anisotropic resize only for finding the grid. Return native pixel centres."""
    # Tilt compresses the steps in y. Retain sufficient initial sampling at
    # both resolutions while bounding the search raster to about 1 MP.
    h,w = image.shape
    sx = 1. if w==640 else .65
    resized = cv2.resize(image,(round(w*sx),round(h*sx*2.6)),interpolation=cv2.INTER_CUBIC)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH|cv2.CALIB_CB_NORMALIZE_IMAGE
    ok,points = cv2.findChessboardCorners(resized,(9,6),flags=flags)
    need(ok and points is not None,'missing_sheet')
    scale = np.array([resized.shape[1]/w,resized.shape[0]/h])
    pts = (points.astype(float).reshape(6,9,2)+.5)/scale-.5
    if pts[0,:,1].mean()>pts[-1,:,1].mean():
        pts = pts[::-1]
    if pts[:,0,0].mean()>pts[:,-1,0].mean():
        pts = pts[:,::-1]
    return np.ascontiguousarray(pts.reshape(54,2))
