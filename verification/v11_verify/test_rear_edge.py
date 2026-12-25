"""Paired ablation on analytic stereo. No live or held-out data."""
from test_parcel_kernel import metadata,scene,native,require,cv2,np
from collections import Counter
def exercise():
    cv2.setNumThreads(1)
    require(native.attach(),"build native kernel")
    meta=metadata()
    cam=meta['cam']
    result=[]
    for tilt,yaw,roll in [(24,0,0),(21,7,-6),(27,-8,6),(22,-4,-9),(29,5,7),(31,0,0)]:
        for shape in [(157.,83.,114.),(191.,49.,109.)]:
            for front in ("clear","seam","ink","both","flat","cut","occluded"):
                options=dict(roll=roll,pitch=tilt,yaw=yaw,dims=shape,flank=3.2 if front in ("seam","both","flat","cut") else 0.,
                        printing=front in ("ink","both","flat","occluded"),
                        fill="poster" if front=="flat" else "box",center=296. if front=="cut" else -5.)
                pixels=scene(cam,**options)
                if front=="occluded":pixels["right"][:300]=0
                raw=pixels.tobytes()
                initial=native.analyze(meta,raw,4);joint=native.analyze(meta,raw,5)
                for tag,r in [("single",initial),("pair",joint)]:
                    row=[front,tag,r["reason"],False,None]
                    if tag=="pair":
                        if front in ("flat","cut","occluded"):
                            require(not r.get("box"),"false solid "+str(options))
                        else:
                            require(r.get("box") and r["lid"]["rear_cells"]>=2,"lost lid "+str(options))
                            require(np.max(abs(np.array(r["box"]["dims"])-shape))<3.,"wrong rim "+str(options))
                    if r.get("box"):
                        row[3]=r["folds"].get("paired",False)
                        row[4]=np.array(r["box"]["dims"])-shape
                    result.append(row)
    return result

if __name__=="__main__":
    results=exercise()
    widths=Counter()
    for kind in ("single","pair"):
        z=[r for r in results if r[1]==kind]
        print(kind,dict(Counter(r[2] for r in z)),sum(r[3] for r in z))
        for face in ("clear","seam","ink","both","flat","cut","occluded"):
            n=sum(r[0]==face and r[4] is not None for r in z)
            widths[kind,face]=n
            print(face,n,"/12")
    require(widths["pair","both"]>widths["single","both"],"no gain on taped lids")
    print("PASS six poses, two aspect ratios, print, tape, floor, truncation, single-eye occlusion")
