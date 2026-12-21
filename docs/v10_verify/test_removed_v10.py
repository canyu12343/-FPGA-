"""Detector-local affine occlusion integral and independent finite differences."""
from train_io import np,require
from geometry_v10.empty_fit import removed
from panel_pose_v9 import integral

def test():
    rng=np.random.default_rng(49106)
    worst=base=0.
    for s in (.45,.92,1.55):
        for span in (.22,2.9,16.):
            vertices=np.array([[0.,0.],[12.,0.],[11.3,span],[.6,span]])
            J=rng.normal(size=(4,2,6))
            points=rng.random((240,2))*[18,span+6.]-[3.,3.]
            level=rng.uniform(16.,210.,len(points))
            gx=rng.normal(0.,15.,size=points.shape)
            val,D=removed(points,vertices,J,s,level,gx)
            flat,dflat=removed(points,vertices,J,s,level,gx*0.)
            m,dm=integral(points,vertices,J,s)
            base=max(base,abs(m*level-flat).max(),abs(dm*level[:,None]-dflat).max())
            eps=1.e-5
            for j in range(7):
                def at(d):
                    p=vertices+d*J[:,:,j] if j<6 else vertices
                    a=s+d if j==6 else s
                    return removed(points,p,J,a,level,gx)[0]
                numeric=(at(eps)-at(-eps))/(2*eps)
                worst=max(worst,abs(numeric-D[:,j]).max())
    print("max_abs",worst,"flat",base)
    require(base<1.e-9 and worst<2.e-5,"derivative failed")
if __name__=="__main__":test()

