"""Can a previously solved rectangle be mistaken for the current target?"""
from pose_bank import (follow,source,sha,WORK,store,np,Path,require,argparse)
from test_motion import shifted
from dev_pixels import stamp
from geometry_v11 import dashboard as ui
from collections import Counter


def previous(a,b,roi=None):
    # Check lighting and geometry on each image and inside the detector ROI.
    # IDs never cross even if a scene is static. No propagation of masks or XYZ.
    rows=[(slice(None),slice(None))]
    if roi is not None:
        u,v,w,h=map(int,roi)
        rows.append((slice(max(0,v//5),h//5+1),slice(max(0,u//5),w//5+1)))
    for where in rows:
        for k in [0,1]:
            delta=np.abs(a[k][where]-b[k][where])
            if not delta.size or np.mean(delta>20)>.09 or float(delta.mean())>11.:return False
        q,r=a[2][where],b[2][where]
        use=a[3][where]&b[3][where]&(q>0)&(r>0)&(q<6144)&(r<6144)
        if use.sum()>=64 and np.mean((np.abs(q-r)>112)[use])>.24:return False
    return True


def mutations(data,rect):
    a,b,q,c=data
    yield 'same',data
    yield 'gain_90',((a*.90).astype("u1"),(b*.90).astype("u1"),q,c)
    yield 'no_confidence',(a,b,q,np.zeros_like(c))
    yield 'lost_depth',(a,b,np.zeros_like(q),c)
    l,t,r,d=np.rint(rect).astype(int)
    blank=c.copy()
    blank[max(0,t-1):d+2,max(0,l-1):r+2]=0
    yield 'roi_loss',(a,b,q,blank)
    patch=blank.copy()
    patch[t:t+3,l:l+3]=c[t:t+3,l:l+3]
    yield 'tiny_roi',(a,b,q,patch)
    yield 'eye_offset',(a,shifted(b,7),q,c)
    for n in (3,10,50):
        yield 'delta_'+str(n),tuple(shifted(v,n) for v in data)


def snap(data):
    return ui.scene(dict(zip(("left","right","disp_q","conf"),data,strict=True)))


def audit(tag,group):
    fields=Counter()
    report=[]
    for i,r,data,cam in follow(tag,group):
        base=r["base"]
        if base.get("box") is None:continue
        prev=snap(data)
        rect=base.get("surface",{}).get("roi")
        hull=np.asarray(base["box"]["left"])
        tight=np.r_[hull.min(0),hull.max(0)]
        fields["n"]+=1
        fields["no_roi"]+=int(rect is None)
        cases={}
        for name,d in mutations(data,tight):
            now=snap(d)
            old=previous(prev,now,rect)
            keep=ui.recency.retain(dict(disp_q=data[2],conf=data[3]),dict(disp_q=d[2],conf=d[3]),base)
            m=ui.compatible(prev,now,rect) and keep
            cases[name]=[bool(old),bool(m)]
            fields[name]+=int(old)
            fields["checked_"+name]+=int(m)
        report.append(dict(i=i,roi=rect is not None,tests=cases))
    require(fields['n'] and all(fields['checked_'+k]==0 for k in
             ('no_confidence','lost_depth','eye_offset','roi_loss','tiny_roi','delta_10','delta_50')),
             'stale geometry')
    name=WORK/("cache_"+stamp()+".json")
    print(group,fields)
    print(name.name,store(name,dict(script=sha(Path(__file__)),dashboard=sha(Path(ui.__file__)),guard=sha(Path(ui.recency.__file__)),
          training=True,initial=sha(source(tag,group)),observations=report,counts=fields),True))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("tag")
    cli.add_argument("group",choices=("rtl","vga"))
    a=cli.parse_args()
    audit(a.tag,a.group)
