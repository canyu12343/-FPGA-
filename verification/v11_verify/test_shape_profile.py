"""Independent Euclidean scenes check each column and pose elimination."""
from itertools import permutations
from types import SimpleNamespace
from dev_pixels import np,cv2,require
from geometry_v11 import field_corner as fc
from geometry_v11.optics.projective import Pose
from geometry_v11.joint import lines,bundle
import handling_rig as rig
import shape_profile as sp


def fixture(i):
    world=rig.world(i)
    cam=dict(rig.CAM,fy=597.,d_cx=-.75)
    axes=world["axes"]
    if i%2:axes=axes[[0,2,1]]
    points=world["position"]+lines.COEFFICIENTS@axes
    pose=Pose.read(points,cam)
    # Generate an exactly contacting mathematical test. In the stress
    # renderer the pose is built at the rig midpoint, but the ground height
    # is measured from the left lens. Nonzero roll makes them differ.
    h=-float(world["up"]@world["position"])
    chart=fc.Chart((world["up"],h),cam)
    eligible=lines.visible(points,cam)
    ed=np.repeat(np.array([(a,b) for a,b,_ in eligible]),7,axis=0)
    pos=np.linspace(.09,.91,7)[None].repeat(len(eligible),0).reshape(-1,1)
    surface=points[ed[:,0]]*(1.-pos)+points[ed[:,1]]*pos
    obs=lines.projection(surface,cam)
    pack=lines.Lines(ed,obs,np.full(len(ed),.4),np.ones(len(ed)),
                     np.ones(len(ed),bool),np.ones(len(ed)))
    ray=[]
    measured=[]
    area=np.zeros(3,int)
    side=np.where(lines.facing(points,cam)[1],lines.BITS,0)
    for j in np.where(lines.facing(points,cam).any(0))[0]:
        cell=np.ones((30,3))*.5
        cell[:,j]=float(side[j]>0)
        cell[:,np.arange(3)!=j]=np.random.default_rng(i+723*j).uniform(.1,.9,(30,2))
        face=world["position"]+cell@axes
        ray.extend(np.c_[face/face[:,2,None],np.full(30,j)])
        measured.extend(cam["fx"]*cam["baseline_mm"]/face[:,2])
        area[j]=len(cell)
    data=bundle.Interior(side,np.array(ray),np.array(measured),np.ones(len(ray))*5.,tuple(area))
    return sp.slabs.System(chart,pose,data,[pack],np.zeros(len(ray)),{},"facets")


def moved(pose,delta):
    turn=cv2.Rodrigues(delta[3:6])[0]
    d=pose.side.copy()
    d[sp.order(pose)]+=delta[6:]
    return Pose(pose.center+delta[:3],pose.axes@turn.T,d,pose.cam)


def run():
    cv2.setNumThreads(1)
    errors=[]
    for i in range(8):
        system=fixture(i)
        base=system.seed
        r,j,_,_,_=sp.derivatives(system,base)
        require(abs(r).max()<1.e-7,"ideal projection")
        shift=np.array([.48,-1.85,.4,.003,-.0014,.007,1.,.82,-.33])
        p=moved(base,shift)
        r,j,w,s,_=sp.derivatives(system,p)
        def value(x):return sp.derivatives(system,moved(p,x))[0]
        for axis in range(9):
            e=np.eye(9)[axis]*(2.e-6 if axis in (3,4,5) else 1.e-4)
            numeric=(value(e)-value(-e))/(2*e[axis])
            diff=np.max(abs(numeric-j[:,axis])/np.maximum(1.,abs(numeric)))
            errors.append(diff)
        a=j*(w/np.sqrt(np.hypot(1.,r/s)))[:,None]
        b=r*(w/np.sqrt(np.hypot(1.,r/s)))
        step=np.linalg.lstsq(a,-b,rcond=None)[0]
        g,h=sp.project(a,b)
        require(np.allclose(step[6:],np.linalg.lstsq(g,-h,rcond=None)[0],rtol=1.e-8,atol=1.e-7),
                "schur mismatch")
        prof=sp.build(system,p)
        require(np.allclose(prof.local,step[6:],atol=1.e-7) and
                np.linalg.eigvalsh(prof.blocks).min()>-1.e-9,"profile mismatch")
    require(max(errors)<1.e-5,"analytic derivative")
    item=[]
    truth=np.array([384.,176.,197.])
    for i,x in enumerate((.34,.85,1.3)):
        bearing=np.array([np.cos(x),np.sin(x),.24])
        delta=np.array([-1.,2.,-1.])*(i+1)
        dim=sp.replicate.Measurement(truth+delta,bearing/np.linalg.norm(bearing),1000.+300.*i)
        item.append((dim,sp.Profile(-delta,np.eye(3),np.eye(3),2.,.07),""))
    for visits in permutations(item):
        r=sp.variants(visits)
        require(all(np.allclose(r["predictions"][m],truth,atol=1.e-6) for m in ("coupled","cluster")),
                "order dependence")
    def partial(missed):
        out=[]
        for (model,p,note),idx in zip(item,missed,strict=True):
            d=p.local.copy()
            # Changing a number in an unmeasured direction cannot change
            # the joint answer. Equal nullspaces must be rejected.
            d[idx]=400.
            u=np.delete(np.eye(3),idx,axis=1)
            out.append((model,sp.Profile(d,p.inverse,p.blocks,p.projection,p.scale_term,u),note))
        return sp.variants(out)
    multiple=partial((0,1,2))
    require(np.allclose(multiple["predictions"]["coupled"],truth,atol=1.e-6),"unsupported direction used")
    absent=partial((2,2,2))
    require(absent["unavailable"]["coupled"]=="unobservable_triple","shared blind direction")
    print("PASS complementary rank-two views and coincident nullspace rejection")
    unavailable=sp.variants(item[:2]+[(item[-1][0],None,"no shape")])
    require(set(unavailable["predictions"])=={"mean","median"} and
            sp.variants([item[0]]*3)["reason"]=="similar_pose","invalid packet")
    print("PASS",len(errors),"numeric derivative columns; max scaled error",max(errors))
    print("PASS 8 eliminated-vs-direct steps, 6 permutations, missing summary and duplicate pose")


if __name__=="__main__":run()
