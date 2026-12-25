"""Generate a same-left-image planar adversary, only for the TRAIN scorer."""
from parallax_field_v9 import np,cv2

def flat_copy(left,scene,dy):
    """Counterfactual right print. For the isolated TRAIN test only."""
    n,b,basis,(fx,fy,cx,cy,B,dcx)=scene
    a,t,k=-fx*B*n/b
    y,x=np.indices(left.shape,dtype="f")
    v=y-dy
    u=cx+(x-cx+k+dcx+t*(v-cy)/fy)/(1.-a/fx)
    return cv2.remap(left,u,v,cv2.INTER_CUBIC,borderMode=cv2.BORDER_REPLICATE)



