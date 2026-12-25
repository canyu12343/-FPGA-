"""Brute-force observed-code oracle plus integrity tests. No field data."""
from temporal_report import (PATHS,METHODS,check_files,count_face,plans,review,group,err,ROOT)
import sys,json,copy
sys.path.insert(0,str(ROOT/"software/host_pc"))
from workstation_depth_v9 import cv2,np
from temporal_order_v9 import select,experiment


def bad(fn,why):
    try:fn()
    except ValueError as e:
        assert why in str(e),(e,why)
        return
    raise AssertionError("accepted "+why)


def oracle(values):
    values=list(map(int,values))
    good=sorted(v for v in values if v!=65535)
    if len(good)<6:return 65535,65535
    m=good[len(good)//2]
    agree=[x for x in good if abs(m-x)<=16]
    if len(agree)<6 or abs(values[-1]-m)>16:return 65535,65535
    target=sum(agree[1:-1])
    count=len(agree)-2
    choice=min((v for v in values[::-1] if v in agree),key=lambda v:abs(count*v-target))
    if abs(values[-1]-choice)>16 or sum(abs(v-choice)<=16 for v in good)<6:choice=m
    return m,choice


def compare():
    rng=np.random.default_rng(24723)
    h,w=64,96
    base=rng.integers(1,6144,(1,h,w))
    q=np.clip(base+rng.integers(-17,18,(8,h,w)),1,6143).astype("<u2")
    q[rng.random(q.shape)<.12]=65535
    q[:,0,:7]=np.array([[100,100,101,100,101,101,101,100],
                         [100,100,100,100,101,101,101,101],
                         [1,1,1,1,1,1,1,65535],
                         [6143]*8,[65535]*8,
                         [333,334,335,336,337,338,65535,339],
                         [400,400,400,416,416,416,432,432]],"<u2").T
    first,choice=np.array([oracle(v) for v in q.reshape(8,-1).T],dtype="<u2").T.reshape(2,h,w)
    f=rng.integers(0,255,(1,2,h,w),dtype="u1").repeat(8,0)
    q0=q.copy()
    images,motion,upper,answer=experiment(f,q)
    assert np.array_equal(q,q0) and np.array_equal(images,f[0])
    assert np.array_equal(upper,first) and np.array_equal(answer,choice)
    assert answer[0,0]==100 and answer[0,1]==101 and answer[0,2]==65535
    assert np.array_equal(answer==65535,first==65535)
    assert ((q==answer).any(0)|(answer==65535)).all()
    assert (answer!=first).sum()>100
    bad(lambda:select(q[:7],first),"format")
    bad(lambda:select(q.astype("i4"),first),"format")
    for k in (0,6144,65534):
        wrong=q.copy()
        wrong[-1,0,0]=k
        bad(lambda:select(wrong,first),"illegal_raw_depth")
    wrong=first.copy()
    wrong[0,2]=1
    bad(lambda:select(q,wrong),"unobserved_median")
    switched=f.copy()
    switched[6,1]=np.clip(f[6,1].astype("i4")+9,0,255)
    bad(lambda:experiment(switched,q),"exposure_step")
    moved=f.copy()
    moved[4,0,12:20,7:16]=0
    bad(lambda:experiment(moved,q),"local_motion")
    print(q.shape,int((first!=65535).sum()),int((first!=answer).sum()),"raw codes compared")


def integrity():
    for zone in PATHS:check_files(zone)
    item=plans("near")[0]
    rec=json.loads((PATHS["near"].parent/"000.json").read_bytes())
    vis=count_face(item["design"])
    run=lambda r:review("near",0,r,item,vis)
    x=run(rec)
    assert set(group([x])["methods"])==set(METHODS)
    corrupted=copy.deepcopy(rec)
    corrupted["output"]["methods"]["pre"]["valid"]-=1
    bad(lambda:run(corrupted),"changed output")
    corrupted=copy.deepcopy(rec)
    corrupted["change"][-1]+=1
    bad(lambda:run(corrupted),"changed bias")
    corrupted=copy.deepcopy(rec)
    corrupted["scores"]["central"]["n"]-=1
    bad(lambda:run(corrupted),"support")
    bad(lambda:run(dict(rec,pixels=1)),"visibility")
    bad(lambda:run(dict(rec,id=1)),"visibility")
    assert not err([100.4]*3,[100.]*3,1.)["ok"]
    assert err([100.2]*3,[100.]*3,1.)["ok"]


if __name__=="__main__":
    if not __debug__:raise RuntimeError("requires assertions")
    cv2.setNumThreads(1)
    compare()
    integrity()
    print("PASS raw-code order, invalids, stale observations, motion and sealed report")

