"""Q6-only hardware-oriented component proposals. No object labels or depth synthesis."""
from locator_survey import Path,ROOT,SIM,OUT,sha,get,store,require,stamp,np,cv2,sys,pins,inputs
from geometry_v10.plane_commands import preflight,plane_q6,reliable

def sources():
    return dict(pins(),tiled=sha(Path(__file__)))
def roll(a,span):
    return cv2.boxFilter(a.astype('f'),-1,(span,span),normalize=False,borderType=cv2.BORDER_CONSTANT).astype('i')

def tile(v,n):
    h,w=v.shape
    return v.reshape(h//n,n,w//n,n).sum((1,3),dtype='i')
def variants(q,c,cfg,n=4):
    p=plane_q6(cfg,q.shape)
    d=q.astype("i")-p
    good=reliable(q,c)&(p>=cfg["floor"])
    # 3 m working envelope plus 20 percent tolerance. This acts only on
    # measured disparity, never on the nominal target distance or ground truth.
    bounded=good&(q>=round(cfg["fb"]/3600.+cfg["dc"]))
    def summarize(key,active,gate):
        count=tile(active,n)
        # Signed departure at two thresholds: a large wrong code cannot
        # outweigh the consensus of several trusted samples.
        weak=active&(d>=gate)
        high=active&(d>=2*gate)
        neg=active&(d<=-gate)
        scr=tile(weak,n)+tile(high,n)-tile(neg,n)-tile(active&(d<=-2*gate),n)
        qsum=tile(np.where(active,q,0),n)
        weight=(n//4)**2
        for span in (3,):
            response=roll(scr,span)
            for k,center in ((36,0),(56,0),(76,-4),(96,-4),(112,0),(140,-4)):
                label=f"{key}{n}_{k}_{center}"
                chosen=(count>=4*weight)&(scr>=center*weight)&(response>=k*weight)
                chosen[[0,-1]]=False
                chosen[:,[0,-1]]=False
                yield label,chosen,count,qsum
    for name,active in (("all",good),("bounded",bounded)):
        yield from summarize(name,active,(cfg["margin"]+1)//2)
    yield from summarize("tail",bounded,cfg["margin"])
def detect(m,count,qsum,cam,n):
    start=m.copy()
    start[1:]&=~m[:-1]
    start[:,1:]&=~m[:,:-1]
    starts=int(start.sum())
    data=dict(found=False,labels=starts,foreground=int(m.sum()))
    if starts>255:return dict(data,reason="labels")
    if not starts:return dict(data,reason="empty")
    nc,label,stats,centers=cv2.connectedComponentsWithStats(m.astype('u1'),connectivity=4)
    top=1+int(stats[1:,4].argmax())
    x,y,w,h,area=map(int,stats[top])
    k=max(4,128//(n*n))
    if area<k:return dict(data,reason="area")
    used=label==top
    u,v=(centers[top]+.5)*n-.5
    avg=qsum[used].sum()/count[used].sum()
    z=cam["fx"]*cam["baseline_mm"]/(avg/64.-cam["d_cx"])
    return dict(data,found=True,area=area,box=[x*n,y*n,(x+w)*n-1,(y+h)*n-1],
                xyz_mm=[(u-cam["cx"])*z/cam["fx"],(v-cam["cy"])*z/cam["fy"],z],
                competitors=int((stats[1:,4]>=k).sum()))
def survey(tag):
    require(tag in ("vga","matrix"),"unsupported group")
    sig=sources()
    results={}
    for k,h,(_,_,q,c),cam in inputs(tag):
        try:cfg=preflight(q,c,cam)
        except (ValueError,np.linalg.LinAlgError) as e:
            results[k]=dict(src=h,reason=str(e),modes={})
            continue
        bank={}
        for n in (4,8):
            for label,m,count,qsum in variants(q,c,cfg,n):
                bank[label]=detect(m,count,qsum,cam,n)
        results[k]=dict(src=h,modes=bank)
        if len(results)%100==0:print(tag,len(results),flush=True)
    require(sig==sources() and len(results)==(160 if tag=="matrix" else 572),"incomplete set")
    name=f"tile_survey_{tag}_{stamp()}"
    print(name,store(SIM/(name+".json"),dict(tag=tag,sources=sig,rows=results,train_only=True,physical=False)),flush=True)

if __name__=="__main__":
    for tag in sys.argv[1:]:survey(tag)
