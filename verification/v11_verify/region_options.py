"""Disparity-only FPGA proposal options. Never fits a desk or receives target annotations."""
from dev_pixels import (np,cv2,cam_ok,observations,ROOT,WORK,sha,store,require,INPUT_SHA,time,Path)
from geometry_v10 import metric_scene_v10 as m
from udp_contest_v9 import reliable

def seeds(q,c):
    y,x=np.ogrid[:q.shape[0],:q.shape[1]]
    v=reliable(q,c)&(q>=64)&(q<=6080)&(x*64>=q.astype("i")+512)&(x<632)&(y>=8)&(y<472)
    d=np.where(v,q,np.uint16(65535))
    yield "raw",v
    yield "zncc",v&(c>=128)
    for delta in (32,64):
        up=(cv2.absdiff(d[1:],d[:-1])<=delta)&v[1:]&v[:-1]
        left=(cv2.absdiff(d[:,1:],d[:,:-1])<=delta)&v[:,1:]&v[:,:-1]
        U=np.pad(up,((1,0),(0,0)))
        L=np.pad(left,((0,0),(1,0)))
        D=np.pad(up,((0,1),(0,0)))
        R=np.pad(left,((0,0),(0,1)))
        yield "past"+str(delta),L&U
        yield "all"+str(delta),L&R&U&D
        yield "vote"+str(delta),(L.astype("u1")+R+U+D)>=3
        yield "cut"+str(delta),((L|R)&(U|D)&(L|~np.pad(v[:,:-1],((0,0),(1,0))))&
                                  (U|~np.pad(v[:-1],((1,0),(0,0)))))

def rank(v,q):
    n,index,stats,centers=cv2.connectedComponentsWithStatsWithAlgorithm(
        v.astype("u1"),4,cv2.CV_32S,cv2.CCL_WU)
    x,y,w,h,a=stats.T
    accept=(x>8)&(x+w<=631)&(y>8)&(y+h<=471)&(w>=7)&(h>=7)&(a>=121)
    accept[0]=False
    # A second, occupancy-protected result checks whether large chains of
    # sparse samples can dominate a dense physical target.
    for label,use in [("",accept),("_solid",accept&(a*3>=w*h))]:
        ix=np.flatnonzero(use)
        ids=ix[np.argsort(-a[ix],kind="stable")[:4]]
        boxes=[]
        for i in ids:
            u,t,ww,hh,count=map(int,stats[i])
            boxes.append([u,t,u+ww-1,t+hh-1,count])
        yield label,boxes

def run(q,c):
    return {name+suffix:boxes for name,a in seeds(q,c) for suffix,boxes in rank(a,q)}

if __name__=="__main__":
    dest=WORK/"region_options_v1.json"
    rows=[]
    source=sha(Path(__file__))
    t=time.perf_counter()
    for i,key,cam,a in observations("vga"):
        cam_ok(a,cam)
        fields=run(*a[2:])
        rows.append(dict(i=i,source=key,box=fields))
        if not i%80:print("frame",i,"elapsed",round(time.perf_counter()-t,2),flush=True)
    require(sha(Path(__file__))==source and len(rows)==572,"input drift")
    print(store(dest,dict(train_only=True,physical=False,data=INPUT_SHA,candidates=rows,source=source)))
