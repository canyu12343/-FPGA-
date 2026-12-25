"""Current evidence vs nested labels, fresh smaller boxes, stale and occluded inputs."""
from unittest.mock import patch
from test_studio_tracking import fake,require,np,cv2,tk,rectangle
from geometry_v11.quality import extent
from geometry_v11 import panels


def move(outer,cam,edge,amount):
    a=np.asarray(outer["corners"]).copy()
    for first,second in ((edge,(edge-1)%4),((edge+1)%4,(edge+2)%4)):
        a[first]+=amount*panels.unit(a[second]-a[first])
    spans=np.linalg.norm(a[[1,3]]-a[0],axis=1).tolist()
    return dict(outer,corners=a.tolist(),xyz=a.mean(0).tolist(),
                left=panels.project(a,cam).tolist(),right=panels.project(a,cam,1).tolist(),observed=spans)


def smaller(data,edge,pixels,sparse):
    left,right,q,conf=[x.copy() for x in data]
    for dx,image in ((0,left),(30,right)):
        rows=[slice(150,155+pixels),slice(150,300),slice(295-pixels,300),slice(150,300)][edge]
        cols=[slice(180-dx,441-dx),slice(436-pixels-dx,441-dx),slice(180-dx,441-dx),
              slice(180-dx,186+pixels-dx)][edge]
        if not sparse:image[rows,cols]=155
        if dx==0:
            q[rows,cols]=12*64
            if sparse:conf[rows,cols]=0
    return left,right,q,conf


def analytic():
    data,cam,seed=rectangle()
    full=tk.fit(data,cam,seed)[0]
    require(full is not None,"rectangle")
    checks=0
    for a in range(4):
        for gap in [8,14,18,31,43]:
            box=move(full,cam,a,gap)
            require(extent.contraction(full,box)==a,f"wrong inner boundary {a} {gap}")
            for off in [False,True]:
                original=smaller(data,a,gap,off)
                test=extent.challenge(original,cam,full,box)
                require(bool(test)==off,f"distinguish new silhouette from missing samples {a} {gap} {off}")
                if off:
                    require(test["optical"] and not test["support"],"unverified border")
                    require(not extent.challenge((original[0],original[1]*0,*original[2:]),cam,full,box),
                            "one eye accepted")
            item=extent.challenge(data,cam,full,box)
            require(item and item["support"]>=10,"no supported strip")
            require(not extent.challenge(data,cam,box,full),"blocked larger")
            require(extent.contraction(full,dict(box,right=full["right"])) is None,"failed stereo")
            require(extent.contraction(full,dict(box,corners=(np.asarray(box["corners"])+[0.,0.,66.]).tolist())) is None,
                    "different depth")
            checks+=1
    require(extent.challenge(data,cam,None,full) is None and extent.challenge(data,cam,full,None) is None,"no shape")
    print("PASS competing borders",checks,flush=True)


def sequence():
    data,cam,seed=rectangle()
    full=tk.fit(data,cam,seed)[0]
    small=move(full,cam,0,31)
    # Inject a fault in detection only. It must not override fresh independent
    # evidence on the larger boundary or ever cause a previous read to coast.
    tr=tk.Tracker()
    for t in range(8):r=tr.update(fake(t,cam,seed),data)
    require(r["stable"],"initial votes")
    missing=(data[0],data[1]*0,*data[2:])
    require(not tr.update(fake(8,cam,seed),missing)["stable"],"stale patch")
    with patch.object(tk,"fit",return_value=(small,"")):
        for i in range(9,18):
            ans=tr.update(fake(i,cam,seed),data)
            if ans["stable"]:
                require(tk.agree(ans["plane"],full) and ans["plane"] is not full,"cropped or cached")
    # Force both hypotheses to fail independently in one exposure.
    with patch.object(tk,"fit",return_value=(small,"")),patch.object(tk,"refit",side_effect=ValueError("hole")):
        for i in range(18,26):
            ans=tr.update(fake(i,cam,seed),data)
            require(not ans["stable"] and "plane" not in ans,"ambiguous output")
    changed=smaller(data,0,31,False)
    for i in range(26,34):ans=tr.update(fake(i,cam,seed),changed)
    require(ans.get("stable") and tk.agree(ans["plane"],small),"real change blocked")
    for i in range(34,39):ans=tr.update(fake(i,cam,seed,2),data)
    require(ans["stable"] and tk.agree(ans["plane"],full),"cross generation")
    print("PASS suppressed nested measurements, independent confirmation, no carry, real changes",flush=True)


if __name__=="__main__":
    import sys
    cv2.setNumThreads(1)
    analytic()
    if "--fixtures" not in sys.argv:sequence()
