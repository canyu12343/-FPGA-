"""Thin printed stripes provide depth only far apart, on the same face.

All cases derive from independent cameras at procedurally generated poses.
Some are split into two physically separate objects at identical depth.
Only geometry may rule out the tempting shortcut across the gap.
"""
from collections import Counter
import upright_contact as contact
from dev_pixels import np,cv2,require
from geometry_v11 import measure
from geometry_v11.studio import chart_search,chart_sample,chart_refresh
from geometry_v11.quality import cloud_profile as xyz


def fixture(i,case):
    s=contact.plan(i)
    rng=np.random.default_rng(842774+i)
    z,f,u,v,inside,_,_=contact.intersections(s,0)
    a,b=s["wh"]
    mode=case
    # In the vertical split the inner gap has no usable disparity for a
    # single unprinted card. In the control it has real, deeper returns.
    if case=="bands":
        verified=(abs(v)<.45*b)&(abs(v)>.11*b)&(abs(u)<.46*a)
    else:verified=(abs(u)>.10*a)&(abs(u)<.46*a)&(abs(v)<.42*b)
    selected=verified&((v<0) if mode=="bands" else (u<0))
    y,x=np.nonzero(selected)
    seed=dict(x0=x.min(),x1=x.max(),y0=y.min(),y1=y.max(),z_mm=float(np.median(f[selected])))
    q,c,_=contact.fixture(s)
    quiet=inside&~verified
    # Weak, inconsistent stereo does not become evidence through joining.
    suspect=rng.uniform(3.,88.,q.shape)
    q[quiet]=np.rint(64.*suspect[quiet]).astype("u2")
    c[quiet]=2
    gap=inside&(abs(u)<.10*a)
    if case=="separate":
        q[gap]=np.rint(64.*contact.CAM["fx"]*contact.CAM["baseline_mm"]/(f[gap]+700.)).astype("u2")
        c[gap]=195
    eyes=[]
    for eye in (0,1):
        _,_,x,y,wall,_,_=contact.intersections(s,eye)
        xx=x[wall]
        yy=y[wall]
        if case=="bands":printed=(abs(yy)>.11*b)&(abs(yy)<.45*b)&(abs(xx)<.46*a)
        else:printed=(abs(xx)>.10*a)&(abs(xx)<.46*a)&(abs(yy)<.42*b)
        base=contact.render(s,eye)
        light=np.full(len(xx),48. if i%2 else 222.)
        grain=contact.fetch(1206+i,xx*.85,yy*.85)
        light[printed]=119.+(np.cos(xx[printed]*1.4)>0)*47.+17.*grain[printed]
        if case=="separate":light[abs(xx)<.10*a]=94.
        base[wall]=light
        smooth=cv2.GaussianBlur(base,(7,7),1.)
        eyes.append(np.clip(np.rint(smooth*(1.-.06*eye)+4.*eye+rng.normal(0.,1.5,q.shape)),0,255).astype("u1"))
    wire=xyz.reference(q,c,xyz.coefficients(contact.CAM)).tobytes()
    return s,(*eyes,q,c),wire,seed


def run():
    cv2.setNumThreads(1)
    counts=Counter()
    errors=[]
    wrong=[]
    for i in range(8):
        for case in ("bars","bands","separate"):
            s,data,wire,seed=fixture(i,case)
            proposal=chart_search.hypothesis(data,contact.CAM,seed)
            why=dict(proposal["reasons"])
            face=rec=None
            ext="-"
            if "site" in proposal:
                ext=np.rint(np.diff(proposal["site"]["bounds"],axis=0).ravel()).astype(int).tolist()
                try:rec=chart_sample.locate(data,contact.CAM,wire,proposal["site"])
                except measure.NUMERIC as exc:why["slot"]=str(exc)
            if "plane" in proposal:
                try:
                    now=chart_refresh.refit(data,contact.CAM,proposal["plane"],seed)
                    face=chart_sample.confirm(data,contact.CAM,now)
                except measure.NUMERIC as exc:why["verify"]=str(exc)
            if case=="separate":
                if face and face["observed"][0]>.60*s["wh"][0]:wrong.append((i,"spanned"))
                if rec:
                    x,y=rec["record"]["uv"]
                    _,_,u,_,_,_,_=contact.intersections(s,0)
                    if abs(u[y,x])<.10*s["wh"][0]:wrong.append((i,"gap"))
            else:
                counts["panels"]+=int(bool(face))
                counts["site"]+=int(bool(rec))
                if face:
                    errors.append(max(abs(face["observed"]/s["wh"]-1.)))
                    if errors[-1]>.035:print("bad",i,case,proposal["method"],face["observed"],s["wh"])
                if not face:print(i,case,ext,why)
    print(dict(counts),"wrong",wrong,"max edge %",100.*max(errors,default=0.))
    require(not wrong and counts["panels"]>=12 and max(errors)<.035,"extent")
    print("PASS interrupted printing")


if __name__=="__main__":
    run()
