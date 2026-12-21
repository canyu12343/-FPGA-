"""Two independent observations: departure from support and desk appearance.

The only disparities are supplied Q6 codes. Neither L/R nor the template are
used to generate new depth codes. The light reference is scalar and is
measured exclusively on distributed, reliable support.
"""
from tile_survey import (Path,ROOT,SIM,OUT,sha,get,store,require,stamp,np,cv2,sys,pins,inputs,
                         preflight,plane_q6,reliable,tile,roll,detect,sources as original)
def sources():
    return dict(original(),optical=sha(Path(__file__)))
def reference_light(l,q,c,cfg):
    p=plane_q6(cfg,q.shape)
    on=reliable(q,c)&(p>=cfg["floor"])&(np.abs(q-p)<=cfg["margin"])
    use=tile(on,8)>=48
    if use.sum()<use.size*.05:raise ValueError("not_enough_background")
    middle=tile(l,8)[use]/64.
    center=float(np.median(middle))
    mad=float(np.median(abs(middle-center)))
    return round(center),max(6,round(1.4826*mad))
def features(l,q,c,cfg,n):
    p=plane_q6(cfg,q.shape)
    d=q.astype("i")-p
    active=reliable(q,c)&(p>=cfg["floor"])&(q>=round(cfg["fb"]/3600.+cfg["dc"]))
    count=tile(active,n)
    qsum=tile(np.where(active,q,0),n)
    half=(cfg["margin"]+1)//2
    def sign(d,t):
        return tile((d>=t)&active,n)-tile((d<=-t)&active,n)
    strong=sign(d,cfg["margin"])
    weak=sign(d,half)
    flash=sign(d,2*cfg["margin"])
    center,bg=reference_light(l,q,c,cfg)
    diff=tile(l,n)-center*n*n
    return count,qsum,weak,strong,flash,diff,bg

def variants(l,q,c,cfg,n):
    count,qsum,weak,strong,flash,diff,bg=features(l,q,c,cfg,n)
    scale=(n//4)**2
    # A measured interior is mandatory, even for a bright tile.
    supported=(count>=4*scale)
    window=roll(diff,3)
    response=roll(weak+strong,3)
    peak=roll(strong+flash,3)
    for d in (1,2,3):
        light=(abs(window)>=(9*n*n)*bg*d)&(abs(diff)>=(n*n)*bg)&(np.sign(window)==np.sign(diff))
        for gate,hi in ((0,112),(12,112),(24,112),(12,144),(36,144),(12,512)):
            chosen=supported&(((response>=gate*scale)&light)|(peak>=hi*scale))
            chosen[[0,-1]]=False
            chosen[:,[0,-1]]=False
            yield f"light{n}_{d}_{gate}_{hi}",chosen,count,qsum

def survey(tag,mode=variants,label="optical_survey",pin=sources,detect_method=detect):
    require(tag in ("vga","matrix"),"unsupported group")
    sig=pin()
    results={}
    for k,h,(l,r,q,c),cam in inputs(tag):
        bank={}
        try:
            cfg=preflight(q,c,cam)
            for n in (4,8):
                for t,m,count,qsum in mode(l,q,c,cfg,n):
                    bank[t]=detect_method(m,count,qsum,cam,n)
        except (ValueError,np.linalg.LinAlgError) as e:
            if str(e) not in ("not_enough_background","no_stereo_support","no_supported_band",
                              "no_visible_table","no_lower_support","too_little_table","support_span",
                              "support_orientation"):raise
            results[k]=dict(src=h,reason=str(e),modes={})
            continue
        results[k]=dict(src=h,modes=bank)
        if len(results)%100==0:print(tag,len(results),flush=True)
    require(sig==pin() and len(results)==(160 if tag=="matrix" else 572),"incomplete set")
    name=f"{label}_{tag}_{stamp()}"
    print(name,store(SIM/(name+".json"),dict(tag=tag,sources=sig,rows=results,train_only=True,physical=False)),flush=True)
    return name
if __name__=="__main__":
    for tag in sys.argv[1:]:
        name=survey(tag)
        from score_tile_survey import score
        score(name,tag,sources,"optical_survey")
