"""Analytic checks on plane displacements and isolated stereo edge rendering."""
from dev_pixels import np,cv2,require
from geometry_v11 import measure
from geometry_v11.quality import seam_height as seams
from geometry_v11.joint import lines
from handling_rig import CAM,world


def draw(p):
    eyes=[]
    for eye,uv in enumerate(lines.projection(p,CAM)):
        k=4
        image=np.full((480*k,640*k),130,"u1")
        for direction,axis in zip(*np.nonzero(lines.facing(p,CAM))):
            poly=uv[lines.COEFFICIENTS[:,axis]==direction]
            pixels=np.rint((poly+.5)*k-.5).astype("i")
            hull=cv2.convexHull(pixels)
            cv2.fillConvexPoly(image,hull,(219,38,179)[axis])
        half=cv2.resize(image,(640,480),interpolation=cv2.INTER_AREA)
        eyes.append(cv2.GaussianBlur(half,(7,7),.85))
    return eyes


def perturb(p,delta,axis,cam):
    corners=p.copy()
    corners[::2]+=delta[0]*axis
    corners[1::2]+=delta[1]*axis
    _,l=lines.basis(corners)
    return dict(measure.geometry(l[[1,2,0]],corners,cam),method="facets")


def run():
    cv2.setNumThreads(1)
    errors=[]
    for n in range(8):
        w=world(n)
        truth=lines.COEFFICIENTS@w["axes"]+w["position"]
        axis=w["up"]
        scale=w["center"][2]/CAM["fy"]
        delta=np.array([-3.,2.])*scale
        test=perturb(truth,delta,axis,CAM)
        exact={name:dict(mm=-float(shift),stable=True)
               for name,shift in zip(("bottom","top"),delta,strict=True)}
        result=seams.rebuild(CAM,test,exact,"both")
        require(np.allclose(result["corners"],truth) and np.allclose(result["dims"],w["dimensions"]),
                "transformation")
        z=np.zeros((480,640),"u1")
        empty=seams.observe([z,z],test,CAM)
        require(not any(v["stable"] for v in empty.values()),"blank accepted")
        eyes=draw(truth)
        a=seams.observe(eyes,test,CAM)
        rejected=seams.observe([eyes[0],z],test,CAM)
        require(not any(v["stable"] for v in rejected.values()),"one eye accepted")
        for key,x in zip(("bottom","top"),delta,strict=True):
            if not a[key]["stable"]:continue
            errors.append(abs(a[key]["mm"]+x)/scale)
    print("accepted",len(errors),"/16 worst px",max(errors))
    require(len(errors)>=12 and max(errors)<1.,"contact edge recovery")
    print("PASS displaced planes, stereo projection, blank, absent second eye")


if __name__=="__main__":run()
