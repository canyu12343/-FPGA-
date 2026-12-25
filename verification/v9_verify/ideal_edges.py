"""Analytical projection audit for the optional two-crease height witness.

Separate scorer, geometry only. Never imported by the estimator. All corners
and edge offsets are ideal. Counts are conditional on the named height test,
not upper bounds on general dimensioning.
"""
from temporal_exchange import ROOT,OUT,sha,plans,require,encode,TRAIN,TRAIN_SHA
from roi_exchange import poses
import sys,math,argparse
from pathlib import Path
sys.path.insert(0,str(ROOT/"software/host_pc"))
from workstation_depth_v9 import np,cv2
from face_witness_v9 import parallax,project_jacobian
from silhouette_v71 import VERTICES
TARGET=OUT.parent/"ideal_edges_train_v9.json"


def audit(m):
    fx,fy,cx,cy,B,dx=[m["cam"][k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx")]
    center=m["z"]*np.r_[m["du"]/fx,m["dv"]/fy,1.]
    a,t=np.radians([m["pitch"],m["yaw"]])
    n=np.r_[0.,-np.cos(a),-np.sin(a)]
    basis=np.array([[1.,0.],[0.,-np.sin(a)],[0.,np.cos(a)]])
    axes=np.stack((math.cos(t)*basis[:,0]+math.sin(t)*basis[:,1],
                   -math.sin(t)*basis[:,0]+math.cos(t)*basis[:,1],n))
    dims=np.array(m["dims"])
    h=dims[-1]
    b=h/2-n@center
    q=np.r_[center@basis,t,dims]
    scene=n,b,basis,(fx,fy,cx,cy,B,dx)
    world=center+((VERTICES-[0.,0.,.5])*dims)@axes
    views=[]
    inside=True
    seams=[]
    for eye in (0,1):
        camera=np.r_[eye*B,0.,0.]
        ray=world-camera
        p=ray[:,:2]/ray[:,2:]*[fx,fy]+[cx-eye*dx,cy]
        require(np.max(abs(p-project_jacobian(q,*scene,eye)[0]))<1e-9,"projection mismatch")
        inside&=bool(np.all((p>=0)&(p<np.array(m["size"]))))
        visible={}
        for axis in range(2):
            loc=(camera-center)@axes[axis]
            if abs(loc)<=dims[axis]/2:continue
            i,j=np.flatnonzero((VERTICES[:,2]==1.)&(VERTICES[:,axis]*loc>0))
            visible[(i,j)]=float(np.linalg.norm(p[i]-p[j]))
        views.append(p)
        seams.append(visible)
    require(inside,"edge outside crop")
    evidence=[]
    for i,j in sorted(seams[0].keys()&seams[1].keys()):
        left,right=views
        span=right[j]-right[i]
        sensitivity=abs(span[1])/np.linalg.norm(span)
        distances=[]
        for k in (.25,.75):
            # Inverse depth is affine along the projected roof edge.
            d=fx*B*((1.-k)/world[i,2]+k/world[j,2])
            pixel=left[i]*(1.-k)+left[j]*k
            desk=-fx*B*(n@np.r_[(pixel-[cx,cy])/[fx,fy],1.])/b
            require(abs(d-desk-d*h/b)<1.e-10,"wrong plane transfer")
            distances.append(float((d-desk)*sensitivity))
        evidence.append(dict(edge=f"{i}-{j}",gap=min(distances),
                             span=min(z[i,j] for z in seams),cos_x=float(sensitivity)))
    ideal={e["edge"]:[0.,0.] for e in evidence}
    available=len(evidence)==2
    gap=max([v["gap"] for v in evidence],default=0.)
    accepted=available and gap>.5
    try:
        got=parallax(q,scene,m["epiy"],[ideal,ideal])["minimum_gap_on_best_axis_px"]
        require(accepted and abs(gap-got)<1e-8,"ideal margin")
    except ValueError as e:
        require(not accepted and str(e)==("no_binocular_height" if available else "one_crease_direction"),
                "parallax gate differed")
    shortest=min([e["span"] for e in evidence],default=0.)
    necessary=available and shortest>=10.
    optical=available and shortest>=max(10.,6.*m["blur"]+6.)
    return dict(seed=m["seed"],z=m["z"],pitch=m["pitch"],fx=fx,H=float(h),desk_b=float(b),
                seam=evidence,gap_px=gap,both=available,parallax=accepted,span10=necessary,
                span_psf=optical,combined=bool(accepted and optical),
                centered_delta_px=float(fx*B*h/(m["z"]*b)))


def histogram(rows):
    def aggregate(data):
        require(len(data) in (10,20),"repeated shapes or missing views")
        a={k:sum(int(x[k]) for x in data) for k in ("both","span10","span_psf","parallax","combined")}
        return dict(a,n=len(data),median_gap_px=float(np.median([d["gap_px"] for d in data])))
    g={}
    for fx,z in sorted({(r["fx"],r["z"]) for r in rows}):
        for pitch in (0,17,37):
            sub=[r for r in rows if (r["fx"],r["z"])==(fx,z) and pitch in (0,r["pitch"])]
            g[f"{int(fx)}_{z}_{pitch}"]=aggregate(sub)
    return g


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    arg=p.parse_args()
    pc=ROOT/"software/host_pc"
    files=[Path(__file__),Path(__file__).with_name("roi_exchange.py"),
           Path(__file__).with_name("temporal_exchange.py"),pc/"face_witness_v9.py",pc/"crease_support_v9.py",
           pc/"rigid_kernels_v9.py",pc/"silhouette_v71.py"]
    photo=plans("near")+plans("far")+poses()
    require(len(photo)==240 and all(a["design"]==b["design"] and a["finish"]!=b["finish"]
        for a,b in zip(photo[::2],photo[1::2])),"appearance pairing")
    rows=[audit(x["design"]) for x in photo[::2]]
    index={(r["seed"],r["fx"]):r for r in rows}
    require(len(index)==120 and sha(TRAIN.read_bytes())==TRAIN_SHA,"duplicate")
    for r in rows[80:]:
        baseline=index[(r["seed"],586.)]
        require(abs(r["gap_px"]-2*baseline["gap_px"])<1e-8 and
                abs(r["desk_b"]-baseline["desk_b"])<1e-9,"field scaling")
    group=histogram(rows)
    record=encode(dict(train_only=True,physical=False,ideal_geometry=True,source=TRAIN_SHA,
                       inputs={d.name:sha(d.read_bytes()) for d in files},group=group,rows=rows))
    f=arg.check or TARGET
    if not arg.check and not f.exists():
        with f.open("xb") as fp:fp.write(record)
    require(f.read_bytes()==record,"wrong optical geometry")
    for k,d in group.items():
        print(k,d["n"],d["both"],d["span10"],d["span_psf"],d["parallax"],d["combined"],round(d["median_gap_px"],4))
    print("PASS",len(rows),"unique ideal camera/pose cases, two-eye edge transfer and height tests",f,sha(record))


if __name__=="__main__":main()

