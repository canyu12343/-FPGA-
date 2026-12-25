"""Project a box onto its measured front plane and fit the outer contour.

This is a geometric diagnostic for a side too narrow for dense disparity.
It never writes disparity. A four-corner rectangle alone is insufficient.
All distances below use the metric Q6 plane recovered by panels.pencil.
"""
import numpy as np
from .panels import need,project,at,unit,Rejected


def side(face,k):
    # a -> b along the chosen edge, v towards the interior of the rectangle.
    c=np.asarray(face["corners"])
    ids=((0,3,1),(1,2,0),(0,1,3),(3,2,0))
    a,b,r=c[list(ids[k])]
    return a,unit(b-a),unit(r-a),float(np.linalg.norm(b-a)),float(np.linalg.norm(r-a))


def geometry(face,k,cam):
    a,u,v,L,H=side(face,k)
    origin=np.array([[0.,0.,0.],[cam["baseline_mm"],0.,0.]])
    F=(a-origin)@face["n"]
    D=(a-origin)@v
    A=(origin-a)@u
    # The optical centres must face this extra wall. If they also see
    # another end wall a five-vertex fit would be ambiguous. Reject it.
    need(min(F)>0 and min(D/F)>.015 and min(A)>0 and max(A)<L,"not_single_return")
    return a,u,v,L,H,F,D,A


def traces(face,k,cam,eyes):
    a,u,v,L,H,F,D,A=geometry(face,k,cam)
    s=face["scale"]
    need(L/s>=40 and H/s>24,"short_rim")
    x=np.linspace(1.5*s,L-1.5*s,max(40,min(480,int(L/s))))
    columns=a+u*x[:,None]
    z=np.arange(-12.,min(H/s*.32,52.)+1.,.5)*s
    lines=columns[:,None,:]+v*z[:,None]
    traces=[]
    for e in range(2):
        value,ok=at(eyes[e],project(lines,cam,e))
        g=(value[:,4:]+2*value[:,3:-1]-2*value[:,1:-3]-value[:,:-4])*.25
        g*=ok[:,4:]&ok[:,:-4]
        offsets=z[2:-2]
        centre=(x>.3*L)&(x<.7*L)
        core=np.abs(offsets)<3*s
        wave=np.median(g[centre],axis=0)
        peak=np.argmax(abs(wave)*core)
        amp=float(abs(wave[peak]))
        need(amp>=6,"weak_return")
        g*=np.sign(wave[peak])
        # Avoid distant printed borders, in particular at the near corners.
        prior=1./(1.+(offsets/(s*15))**2)
        peak=np.argmax(g*prior,axis=1)
        y=offsets[peak]
        w=np.maximum(g,0)**2*(abs(offsets-y[:,None])<=s*1.5)
        y=(w@offsets)/np.maximum(1.e-8,w.sum(1))
        mass=np.max(g,axis=1)
        good=(mass>max(5.,amp*.17))&(y>=offsets[2])&(y<=offsets[-3])
        conf=np.minimum(1.,mass/(.55*amp))*good
        need(np.mean(good)>.55 and good[centre].mean()>.65,"broken_return")
        traces.append((y,conf))
    return (x/s,np.array([t[0] for t in traces])/s,np.array([t[1] for t in traces]),
            F/s,D/s,A/s,L/s,H/s)


def model(x,L,F,D,A,t):
    # Normalised camera centres are (A,-D,-F). After projection into the
    # plane of the visible face, the far edge moves from h to
    # h-(D+h)*t/(F+t). The connecting edges terminate where they meet it.
    # A corner cut-off is expected at x=A*t/(F+t), also at the other end.
    wet=np.minimum(x[None,:]/A[:,None],(L-x[None,:])/(L-A)[:,None])
    t=np.atleast_1d(t)[:,None,None]
    return np.minimum(wet,t/(F[:,None]+t))


def fit(trace,sensor=None):
    x,y,c,F,D,A,L,H=trace
    if sensor is not None:
        c=c.copy()
        c[1-sensor]=0.
    xnorm=x/L-.5
    def solve(t):
        fractions=model(x,L,F,D,A,t)
        a=1.-fractions
        b=fractions*D[:,None]+y
        # Fit the intercept and allow small tilt of the estimated edge
        # about its centre. Shared slope, no per-eye thickness correction.
        weight=c[None,:,:]
        for step in range(5):
            w=weight*a
            m0=(w*a).sum((1,2))
            m1=(w*xnorm).sum((1,2))
            m2=(weight*xnorm**2).sum((1,2))+1.
            b0=(w*b).sum((1,2))
            b1=(weight*xnorm*b).sum((1,2))
            det=m0*m2-m1*m1
            h=(m2*b0-m1*b1)/det
            slope=(m0*b1-m1*b0)/det
            err=b-a*h[:,None,None]-xnorm*slope[:,None,None]
            weight=c/np.sqrt(1.+(err/.6)**2)
        energy=(c*(np.sqrt(.36+err**2)-.6)).sum((1,2))+.5*slope**2
        return energy,h,slope,err
    # Uniform sampling in projected corner displacement, then a local scan.
    limit=min(max(L,H)*3.,2.*F.min())
    p=F.mean()
    r=np.linspace(0.,limit/(limit+p),96)
    t=p*r/(1-r)
    e=solve(t)[0]
    i=int(e.argmin())
    fine=np.linspace(t[max(0,i-1)],t[min(len(t)-1,i+1)],31)
    ticks=np.unique(np.r_[t,fine])
    cost,h,skew,residual=solve(ticks)
    j=int(cost.argmin())
    z=float(ticks[j])
    # One independent 5-pixel block displaced by 1 pixel. Report as
    # a sensitivity band only. This is not a confidence interval.
    band=ticks[cost<=cost[j]+5.*(np.sqrt(1.36)-.6)]
    fraction=z/(F+z)
    change=(D+h[j])*fraction
    gap=np.stack((fraction*A,fraction*(L-A)),axis=1)
    delta=residual[0]-residual[j]
    corner=(np.abs(delta)>=.8)&(c>.35)
    stable=corner&(np.abs(residual[j])<1.25)
    pos=stable.sum(1)
    good=c>.35
    return dict(width_px=float(z),h_px=float(h[j]),tilt_px=float(skew[j]),
        band_px=[float(min(band)),float(max(band))],cost=float(cost[j]),gain=float(cost[0]-cost[j]),
        p80_px=float(np.percentile(abs(residual[j][good]),80)),rise_px=change.tolist(),
        corner_width_px=gap.tolist(),corners=pos.tolist(),count=good.sum(1).tolist())


def solve(face,cam,eyes):
    answers=[]
    for k in range(4):
        try:trace=traces(face,k,cam,eyes)
        except Rejected:continue
        both=fit(trace)
        separate=[fit(trace,e) for e in range(2)]
        s=face["scale"]
        lo,hi=both["band_px"]
        width=both["width_px"]
        values=[r["width_px"] for r in separate]
        # Keep a diagnostic hypothesis distinct from a publishable model.
        reasons=[]
        if min(both["corners"])<6 or min(both["rise_px"])<4:reasons.append("unobserved_corners")
        if both["gain"]<12 or both["p80_px"]>1.25:reasons.append("no_clear_kink")
        if hi-lo>.30*width or lo<=0:reasons.append("weak_depth")
        if np.ptp(values)>.20*width:reasons.append("eyes_disagree")
        if abs(both["tilt_px"])>3:reasons.append("tilted")
        if not 0<=both["h_px"]<trace[-1]*.50:reasons.append("wrong_seam")
        answers.append(dict(edge=k,both=both,views_mm=[s*v for v in values],thickness_mm=s*width,
                    front_shorten_mm=s*both["h_px"],band_mm=[s*lo,s*hi],issues=reasons,
                    role="diagnostic_only"))
    return answers
