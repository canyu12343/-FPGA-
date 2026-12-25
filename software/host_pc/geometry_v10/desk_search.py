"""Disambiguate shallow faces without using a catalogue or distance class.

A nearly front-facing box permits a height/depth trade along the silhouette.
Generate material-independent alternatives by fixing a single span and
preserving the measured two-eye envelope. All alternatives are scored with
the SAME pixels, photometric covariance, support and Q6-backed face anchors.
"""
from .desk_lines import np,need,unpack,setup,lines,optimize,project_jacobian
from .opaque_desk import observations,FAIL
from scipy.optimize import least_squares

def envelope(p,sc,axis,value):
    n,b,_,_=sc
    need(3.1<value and (axis!=5 or value<b-3.1),"bad_span")
    angles=np.arange(72)*(2.*np.pi/72.)
    normal=np.column_stack((np.cos(angles),np.sin(angles)))
    target=[(project_jacobian(p,*sc,i)[0]@normal.T).min(0) for i in (0,1)]
    use=np.arange(6)!=axis
    def pose(x):
        t=p.copy()
        t[axis]=value
        t[use]=x
        return t
    def f(x,grad=False):
        u=pose(x)
        output=[]
        for i in (0,1):
            xy,j=project_jacobian(u,*sc,i)
            z=xy@normal.T
            winner=z.argmin(0)
            if grad:output.append(np.einsum("ij,ijk->ik",normal,j[winner])[:,use])
            else:output.append(z.min(0)-target[i])
        return np.concatenate(output)
    sol=least_squares(f,p[use],jac=lambda x:f(x,True),loss="soft_l1",f_scale=.45,
                 x_scale="jac",max_nfev=28,bounds=(np.array([-np.inf]*3+[3.]*3)[use],
                                                      np.array([np.inf]*5+[b-3.])[use]))
    need(sol.success and np.sqrt(np.mean(sol.fun**2))<.85,"span_outside_envelope")
    return pose(sol.x)

def alternatives(ref,info,sc,obs):
    # Local observability is worse for the thinnest dimension. Re-seed both
    # directions along it. The optical roof constraint gives an extra start.
    i=3+int(np.argmin(ref[3:]))
    widths=list(zip([i]*4,ref[i]*np.array([.55,.80,1.30,1.90])))
    for m in obs:
        if m["axis"]==2:
            h=sc[1]*(1.-m["desk"]/m["disparity"])
            widths.insert(0,(5,h))
    done=[]
    for axis,w in widths:
        if abs(w-ref[axis])<.4 or any(abs(w-a)<.4 and ia==axis for ia,a in done):continue
        try:q=envelope(ref,sc,axis,w)
        except FAIL:continue
        done.append((axis,w))
        yield axis,q

def trial(arr,rec,back,seed,method):
    p=np.array(seed["start"]["start"])
    obs=seed["obs"]
    sc=unpack(rec["table"])
    def prepare(q):
        return [setup(im,b,q,sc,e,rec,"smooth") for e,(im,b) in enumerate(zip(arr[:2],back))]
    eyes=prepare(p)
    def step(start,blur):
        return optimize(start,sc,arr[0].shape,eyes,obs,spread=blur,weight=4.,evaluate=lines)
    ref,prior=step(p,.94)
    fits=[(ref,prior)]
    if method!="recenter":
        for axis,q in alternatives(ref,prior,sc,obs):
            try:
                a,b=step(q,prior["blur"])
                fits.append((a,b))
            except FAIL:continue
    w=min(range(len(fits)),key=lambda i:fits[i][1]["loss"])
    q,info=fits[w]
    report=dict(first=ref.tolist(),winner=w,losses=[s["loss"] for a,s in fits],
           starts=[a.tolist() for a,s in fits],before_recenter=q.tolist(),recenter=False)
    if method in ("recenter","both"):
        # A second, recentered sampling may not be used to rank the hypotheses.
        try:
            eyes=prepare(q)
            obs2,_=observations(arr[:2],arr[2],arr[3],sc,q,rec["sigma"],rec["desk"])
            q,info=optimize(q,sc,arr[0].shape,eyes,obs2,spread=info["blur"],weight=4.,evaluate=lines)
            seed["obs"]=obs2
            report["recenter"]=True
        except FAIL as ex:report["recenter_issue"]=str(ex)
    return q,dict(info,search=report)

