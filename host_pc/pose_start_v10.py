"""Common optical coordinates for measured v9 and binocular outline seeds."""
from silhouette_seed_v10 import (register,transport,project_jacobian,scene_dict,
                                 np,cv2,bounds,need,FAIL,box_iou)
from edge_bundle_v9 import geometry


def sign_at(left,corners):
    x,y,r,b=bounds(corners)
    h,w=left.shape
    need(x>5 and y>5 and w-r>6 and h-b>6,"clipped_box")
    roi=left[y-5:b+6,x-5:r+6]
    mask=np.zeros_like(roi)
    cv2.fillConvexPoly(mask,cv2.convexHull(np.rint((corners-[x-5,y-5])*16).astype("i")),1,shift=4)
    core=cv2.erode(mask,np.ones((5,5),"u1"))>0
    outer=cv2.dilate(mask,np.ones((7,7),"u1"))==0
    need(core.sum()>=9 and outer.sum()>=30,"too_small")
    diff=float(np.median(roi[core])-np.median(roi[outer]))
    return (1 if diff>=0 else -1),abs(diff)

def begin(images,q,c,cal,current):
    pose,scene=geometry(current,cal)
    sigma=float(current["desk_noise_px"])
    uv=project_jacobian(pose,*scene,0)[0]
    sign,contrast=sign_at(images[0],uv)
    try:
        fresh,desk=register(images,q,c,scene,pose,sigma)
        start=transport(pose,scene,fresh)
        good=True
    except FAIL as e:
        fresh,start=scene,pose.copy()
        desk=dict(shift_y_px=0.,reason=str(e))
        good=False
    return dict(table=scene_dict(fresh),initial_table=scene_dict(scene),raw=pose.tolist(),
                start=start.tolist(),sigma=sigma,desk=desk,polarity=sign,
                contrast=contrast,registered=good,
                boxes=[bounds(project_jacobian(pose,*scene,i)[0]).tolist() for i in (0,1)])
