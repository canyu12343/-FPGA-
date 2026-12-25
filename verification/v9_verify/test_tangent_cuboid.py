"""Independently constructed tangent planes at several distances and yaws."""
from test_desk_registration import np,cv2
from tangent_cuboid_v9 import dimensions
from itertools import product


def exact():
    ntest=0
    for pitch,z in [(18.,490.),(27.,1040.),(35.,2210.),(53.,2850.)]:
        t=np.deg2rad(pitch)
        n=np.array([.03,-np.cos(t),-np.sin(t)])
        n/=np.linalg.norm(n)
        a=np.cross(n,[1.,0.,0.])
        a/=np.linalg.norm(a)
        basis=np.column_stack((a,np.cross(n,a)))
        xy=basis@np.array([.9*z,.04*z])
        b=.5*z
        cam=(587.,583.,320.,239.,30.37,.19)
        dy=-.14
        for yaw in (.054,.24,.747,1.347):
            x=np.cos(yaw)*basis[:,0]+np.sin(yaw)*basis[:,1]
            y=np.cos(yaw)*basis[:,1]-np.sin(yaw)*basis[:,0]
            actual=[164.,64.,43.]
            pts=np.asarray([xy+i*82*x+j*32*y+(k-b)*n for i,j,k in product((-1,1),(-1,1),(0.,43.))])
            pair=[]
            for eye in (0,1):
                cloud=pts-[eye*cam[4],0.,0.]
                px=cloud[:,:2]*cam[:2]/cloud[:,2:]+[cam[2]-eye*cam[5],cam[3]+eye*dy]
                pair.append(dict(vertices=px))
            q,proof=dimensions(pair,(n,b,basis,cam),dy)
            got=[*sorted(q[3:5],reverse=True),q[5]]
            assert proof["rms_px"]<1.e-5 and np.allclose(actual,got,atol=.001),(pitch,yaw,q,proof)
            ntest+=1
    print("PASS stereo supporting planes, analytic height, unequal focal lengths, off-axis and vertical shift",ntest)


if __name__=="__main__":
    cv2.setNumThreads(1)
    exact()
