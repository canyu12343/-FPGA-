"""Verify spread, direction and rejection before running on development captures."""
from dev_pixels import np, require
from geometry_v11.joint import edge_spread as lens
from scipy.special import ndtr


def main():
    y,x = np.mgrid[0:128,0:166]
    rng=np.random.default_rng(781033)
    rows = []
    for alpha in (0., .4, .71, 1.2, 1.58, 2., 2.9, 3.8):
        tangent = np.array([np.cos(alpha),np.sin(alpha)])
        normal = tangent[[1,0]]*[1,-1]
        a,b = np.array([80.,62.])+np.array([[-49.],[49.]])*tangent
        depth = (x-80.)*normal[0]+(y-62.)*normal[1]
        for sigma in (.65,1.,1.6,2.):
            for delta in (-1.25, .875):
                for sign in (-1,1):
                    im = 120.+sign*147.*(ndtr((depth-delta)/sigma)-.5)+rng.normal(0.,.8,x.shape)
                    r=lens.positions(np.rint(im).astype("u1"),a,b)
                    use = r["good"]
                    require(use.mean()>.93,"no simple edge")
                    width = float(np.median(r["width"][use]))
                    location = float(np.median(r["displacement"][use]))
                    rows.append((abs(width-sigma*lens.WIDTH), abs(location-delta)))
    worst = np.max(rows,0)
    require(worst[0]<.16 and worst[1]<.075, "slope correction")
    for v in (np.ones((12,15))*83, rng.uniform(0,255,(120,15)),
              np.tile([40,185,40,185,40]*3,(8,1)),np.tile(np.linspace(60,66,15),(5,1))):
        require(not lens.profile(v)[-1].any(),"spurious step")
    print("PASS",len(rows),"directions, polarities and offsets. Worst median errors", worst)


if __name__=="__main__":
    main()
