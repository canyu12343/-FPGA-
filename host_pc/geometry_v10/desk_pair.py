"""Two independently acquired stereo observations of the same rigid object.

Only three spans are shared. Pose, blur, plane, optics, albedo, texture and
all the measured ray constraints are separate per observation. An operator
must establish association; the solver cannot infer object identity.
"""
from .desk_lines import np,unpack,need,lines,setup,project_jacobian
from .opaque_desk import geometry,constraint,panels,FAIL

class View:
    def __init__(self,arr,rec,back,data,mode):
        self.sc=unpack(rec["table"])
        self.obs=data["obs"]
        self.p=np.asarray(data["fit"],float)
        self.z=np.r_[self.p,data["stats"]["blur"]]
        self.order=np.r_[np.argsort(-self.p[3:5]),2]
        self.extent=self.p[3:][self.order]
        self.units=geometry(self.p,self.sc)[0][2]/self.sc[-1][0]
        self.pose_scale=self.units*np.array([1.,1.,1./max(self.extent)])
        self.shape=arr[0].shape
        src=self.p if mode=="centered" else np.array(data["start"]["start"])
        self.aperture=[setup(im,m,src,self.sc,e,rec,"smooth")
                       for e,(im,m) in enumerate(zip(arr[:2],back))]
        self.origin=[project_jacobian(src,*self.sc,e)[0] for e in range(2)]

    def evaluate(self,v):
        need(np.isfinite(v).all() and min(v[3:6])>2.5 and v[5]<self.sc[1]-3.
             and .38<v[6]<1.95,"invalid_pose")
        move=0.
        loss=0.
        g=np.zeros(7)
        H=np.zeros((7,7))
        for e,o in enumerate(self.aperture):
            uv,f=panels(v[:6],*self.sc,e)
            need(len(f)==len(o["faces"]) and all(np.array_equal(u,w) for u,w in zip(f,o["faces"])),
                 "panel_order")
            need((uv>=4.).all() and (uv<np.array(self.shape[::-1])-5.).all(),"partial")
            move=max(move,float(np.linalg.norm(uv-self.origin[e],axis=1).max()))
            need(move<12.,"excessive_motion")
            value=lines(o,v,self.sc,e)
            loss+=value["loss"]*.25
            g+=value["g"]*.25
            H+=value["H"]*.25
        for m in self.obs:
            r,j=constraint(v[:6],self.sc,m)
            w=1./np.hypot(1.,r/3.)
            loss+=9.*(1./w-1.)
            g+=w*r*j
            H+=w*np.outer(j,j)
        return loss,g,H,move

def fit(views,swap=False):
    need(len(views)==2,"need_two_views")
    places=[]
    for i,v in enumerate(views):
        order=v.order.copy()
        if i and swap:order[:2]=order[1::-1]
        places.append(np.r_[3*i:3*i+3,6+order,9+i])
    initial=[v.evaluate(v.z) for v in views]
    # First joint step uses the full information matrices, including the
    # centre/span cross terms. Diagonal weighting breaks a near-tangent edge.
    scale=np.r_[views[0].pose_scale,views[1].pose_scale,
                np.full(3,np.mean([v.units for v in views])),.23,.23]
    K=np.zeros((11,11))
    rhs=np.zeros(11)
    for idx,view,(f,g,H,m) in zip(places,views,initial):
        K[np.ix_(idx,idx)]+=H
        rhs[idx]+=H@view.z
    seed=np.linalg.solve(K,rhs)
    def objective(a):
        f=0.
        grad=np.zeros(11)
        info=np.zeros((11,11))
        motions=[]
        for idx,view in zip(places,views):
            l,g,H,move=view.evaluate(a[idx])
            f+=l
            grad[idx]+=g
            info[np.ix_(idx,idx)]+=H
            motions.append(move)
        return f,grad,info,motions
    best=objective(seed)
    x=seed
    lm=.01
    converged=False
    for j in range(32):
        f,g,H,motions=best
        M=H*scale*scale[:,None]
        delta=-np.linalg.solve(M+np.diag(lm*np.maximum(np.diag(M),.05)),g*scale)
        magnitude=max(abs(delta))
        if magnitude<.001 and lm<.5:
            converged=True
            break
        nxt=x+delta*scale/max(1.,magnitude/1.25)
        try:test=objective(nxt)
        except FAIL:test=None
        if test is None or test[0]>=f:
            lm*=5.
            if lm>100.:break
            continue
        gain=f-test[0]
        x,best=nxt,test
        if lm<.5 and gain<.001 and magnitude<.02:
            converged=True
            break
        lm=max(.0001,lm/3.)
    loss,g,H,motions=best
    covariance=np.linalg.inv(H)[6:9,6:9]
    need(np.isfinite(covariance).all(),"unstable_estimate")
    return dict(spans=x[6:9].tolist(),poses=[x[idx[:6]].tolist() for idx in places],
            loss=float(loss),loss_delta=float(loss-sum(a[0] for a in initial)),
            estimate_only=seed[6:9].tolist(),converged=converged,swap=swap,steps=j+1,
            movement=motions,formal_mm=np.sqrt(np.maximum(0.,np.diag(covariance))).tolist(),
            blur=x[9:].tolist(),field_verified=False)

def combine(observations,mode="original"):
    need(len(observations)==2 and mode in ("centered","original"),"profile")
    views=[View(*v,mode) for v in observations]
    scores=[]
    for swap in (False,True):
        if swap and all(v.extent[0]>1.25*v.extent[1] for v in views):continue
        try:scores.append(fit(views,swap))
        except FAIL:continue
    need(scores,"joint_fit_failed")
    return min(scores,key=lambda s:s["loss"])

