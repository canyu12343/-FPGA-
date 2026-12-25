"""Two independent image line fits, four-corner aspect and tile triangulation."""
import dev_pixels
import wall_meter as wall
from geometry_v11 import panels
from geometry_v11.joint import lines
from test_seam import draw,perturb,CAM,world,np,cv2,require


def reference(world,cam,axis,positive):
    axis=int(axis)
    j=3-axis
    i=int(positive)<<axis
    vertices=lines.COEFFICIENTS@world["axes"]+world["position"]
    face=vertices[[i,i+(1<<j),i+(1<<j)+1,i+1]]
    plane=world["axes"][axis]
    plane=plane*(cam["fx"]*cam["baseline_mm"]/(plane@face[0]))
    width=np.linalg.norm(world["axes"][j])
    return vertices,face,plane,width


def run():
    cv2.setNumThreads(1)
    errors=[]
    analytic=0
    for i in range(8):
        obj=world(i)
        h=obj["dimensions"][-1]
        xyz=lines.COEFFICIENTS@obj["axes"]+obj["position"]
        for cam in [CAM,dict(CAM,d_cx=-.53,fy=592.)]:
            for sign,axis in zip(*np.nonzero(lines.facing(xyz,cam)),strict=True):
                if axis==0:continue
                _,face,plane,width=reference(obj,cam,axis,sign)
                pair=lines.projection(face,cam)
                pts,report=wall.estimate(pair,plane,cam)
                require(np.max(abs(pts-face))<1.e-7,"rays")
                require(abs(report["height_mm"]-h)<1.e-6 and abs(report["width_mm"]-width)<1.e-6,
                        "metric dimensions")
                for aspect,tilt in report["aspect_optical"]:
                    require(abs(aspect/(h/width)-1.)<1.e-4 and tilt<1.e-4,"monocular aspect")
                analytic+=1
        # Independent images and codes for the wider of the two visible walls.
        j=int(lines.facing(xyz,CAM)[1,2])
        _,face,plane,width=reference(obj,CAM,2,j)
        yy,xx=np.indices((480,640))
        rays=panels.rays(np.c_[xx.ravel(),yy.ravel()],CAM)
        dense=(rays@plane).reshape(480,640)
        valid=np.zeros_like(yy,dtype="u1")
        cv2.fillConvexPoly(valid,np.rint(panels.project(face,CAM)).astype("i"),1)
        codes=np.clip(np.rint(64.*dense),0,6143).astype("u2")
        model=perturb(xyz,[-1.,1.],obj["up"],CAM)
        images=draw(xyz)
        all_ok,_=wall.faces(model,CAM,images,(codes,valid!=0))
        for f in all_ok:
            if f.axis!=1:continue
            r=f.diagnostics
            errors.append(max(abs(r["height_mm"]/h-1.),abs(r["width_mm"]/width-1.))*100.)
        missing,_=wall.faces(model,CAM,images,(codes,valid==2))
        require(not missing,"no Q6, no 3D")
        wrong,_=wall.faces(model,CAM,(images[0],np.zeros_like(images[1])),(codes,valid!=0))
        require(not wrong,"no right image, no 3D")
    print(analytic,"exact, accepted",len(errors),"of 8 rendered front panels",np.round(errors,3))
    require(analytic>=24 and len(errors)>=4 and max(errors)<2.5,"rendered panels")
    print("PASS aspect, stereo rays, raw Q6 plane, missing eye, missing Q6")


if __name__=="__main__":run()
