"""Two visible vertical faces, thin and printed boxes, camera roll and difficult contrast."""
from test_roof import metadata,scene,known_center,cv2,np,Counter,require
from geometry_v11 import support_vote as sv,island_native as im


def angled():
    for j,(d,dims) in enumerate(((477.,(142.,59.,93.)),(740.,(187.,86.,121.)),(1150.,(220.,71.,147.)))):
        for pitch in (17.,29.):
            for yaw in (-58.,-45.,-34.,-22.,22.,34.,45.,58.):
                for k,(roll,grey) in enumerate(((0.,(40,216,136,86)),(9.,(24,79,132,118)),
                                                  (-6.,(100,184,147,54)))):
                    yield dict(dist=d,dims=dims,yaw=yaw,pitch=pitch,center=(k-1)*(d*.045),roll=roll,
                        desk=d*np.tan(np.radians(pitch))+.5*dims[2],level=grey,printing=k==2)


def error(o,cam,box):
    size,actual=np.asarray(o["dims"]),np.asarray(box["dims"])
    angle=np.radians(o["roll"])
    cr,sr=np.cos(angle),np.sin(angle)
    rot=np.array([[cr,-sr,0.],[sr,cr,0.],[0.,0.,1.]])
    target=rot@known_center(o)
    distance=np.linalg.norm(target-[cam["baseline_mm"]*.5,0.,0.])
    return np.abs(100.*np.r_[actual/size-1.,box["volume_cm3"]*1000./size.prod()-1.,
                             box["rig_range_mm"]/distance-1.])


def assess(variants):
    m=metadata()
    cam=m["cam"]
    tally={name:Counter() for name in variants}
    results={name:[] for name in variants}
    for j,o in enumerate(angled()):
        raw=scene(cam,**o).tobytes()
        for name,fn in variants.items():
            v=fn(m,raw)
            tally[name][v["reason"]]+=1
            if v.get("box"):
                require(not v["box"]["accuracy_verified"] and v["lid"]["rear_cells"]>=2,"bad result")
                e=error(o,cam,v["box"])
                results[name].append(e)
                if max(e[:3])>10.:print("outlier",j,name,e.round(2),flush=True)
    for name,items in results.items():
        print(name,tally[name],flush=True)
        if items:
            print("L W H V distance in %",np.percentile(items,[50,90,100],axis=0).round(3),
                  "joint2",(np.max(items,axis=1)<2.).sum(),flush=True)
    return results


if __name__=="__main__":
    cv2.setNumThreads(1)
    require(sv.attach() and im.attach(),"missing native solver")
    assess({"optical":im.camera,"strata":sv.camera,"components":lambda m,b:sv.camera(m,b,4),
            "returns":lambda m,b:sv.camera(m,b,5),"narrow":lambda m,b:sv.camera(m,b,6)})
