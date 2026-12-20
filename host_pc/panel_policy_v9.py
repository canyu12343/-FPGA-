"""Independent acceptance for geometric reconstruction of low-texture panels.

The support, image creases, raw disparity quadrants, pose sensitivity and
surface location are distinct tests. Neither calibration truth nor size labels
can enter the solver. This evidence is conditional on the calibration in use.
"""
import math
from workstation_depth_v9 import np
from contest_geometry_v9 import box_pose,camera_ok
from contest_precision_v9 import FACTOR,budget
from contest_decision_v9 import dimensions,vector
from surface_sparse_v9 import valid_proof
POLICY="osc9-panel-fusion-1"


def sufficient(value,reason):
    if not value:raise ValueError(reason)


def quadrants(proof):
    q=proof["quadrants"]
    sufficient(len(q)==4,"panel_quadrants")
    a=b=n=areas=0
    for row in q:
        x,y,z=row
        sufficient(all(isinstance(t,int) and t>=0 for t in row) and x+y<=z,"panel_votes")
        a+=x;b+=y;n+=z
        areas+=int(x>=3 and x>y and z>=6)
    sufficient((a,b,n,areas)==tuple(proof[k] for k in ("verified","flat","measured","sectors")) and
               a>=20 and a>b and areas>=3 and 0<proof["support_pct"]<=100,"panel_depth_support")


def edge_margin(proof):
    votes=[]
    directions=set()
    for edge in proof["comparisons"]:
        x,y=map(int,edge["edge"].split("-"))
        sufficient({x,y}<={1,3,5,7} and x^y in (2,4),"panel_edges")
        directions.add(x^y)
        ends=edge["error_px"]
        sufficient(len(ends)==2,"panel_edge_ends")
        terms=[vector(t,2) for t in ends]
        votes.append(min(abs(flat)-abs(real) for real,flat in terms))
    sufficient(directions=={2,4} and max(votes)>.5 and
               math.isclose(max(votes),proof["minimum_gap_on_best_axis_px"],abs_tol=1.e-8),"panel_parallax")


def pose(proposal,cam):
    q=vector(proposal["q"],6)
    n=vector(proposal["normal"],3)
    b=float(proposal["distance_mm"])
    sufficient(n[1]<-.12 and n[2]<-.04 and abs(n[0])<.55 and math.isfinite(b) and b>q[5]+3.,
               "panel_support_pose")
    dims=dimensions(q)
    fitted=dict(plane_n=n,plane_d=b,center_table_mm=q[:2],yaw_rad=q[2],dims_xy_mm=q[3:5],
                L_mm=dims[0],W_mm=dims[1],H_mm=dims[2])
    return dims,box_pose(fitted,cam)


def common_region(position,model,shape):
    pts=np.asarray(model["corners_px"])
    h,w=shape
    sufficient(np.isfinite(pts).all() and pts.shape==(8,2) and np.all(pts>=3.)
               and np.all(pts<=[w-4,h-4]),"panel_clipped")
    x,y,X,Y=map(float,position["box"])
    sufficient(0<=x<X<w and 0<=y<Y<h and x-.5<=position["u"]<=X+.5 and y-.5<=position["v"]<=Y+.5,
               "unlocated_panel")
    a,b=pts.min(0)
    c,d=pts.max(0)
    common=max(0.,min(X,c)-max(x,a)+1)*max(0.,min(Y,d)-max(y,b)+1)
    overlap=common/((X-x+1)*(Y-y+1)+(c-a+1)*(d-b+1)-common)
    sufficient(overlap>=.60,"panel_location_mismatch")
    return float(overlap)


def verify(quality,dims,cam,model=None):
    camera_ok(cam)
    sufficient(quality.get("policy")==POLICY and quality.get("method")=="panels"
               and quality.get("conditional") is True and bool(quality["primary_reason"]),"panel_policy")
    s=quality["panel"]
    sufficient(s["supported"] is True and "reject" not in s,"unsupported_panel")
    candidate,expected=pose(s,cam)
    sufficient(np.allclose(candidate,dims,atol=1.e-6,rtol=0),"panel_extents")
    if model is not None:
        for key in ("xyz_mm","image_center","corners_px","corners_xyz_mm","range_mm"):
            sufficient(np.allclose(expected[key],model[key],atol=1.e-5,rtol=0),"panel_corners")
    desk,fit,roof=s["desk"],s["fit"],s["roof"]
    quadrants(roof)
    edge_margin(s["parallax"])
    z=roof["median_mm"]
    fb=cam["fx"]*cam["baseline_mm"]
    sufficient(.46<fit["blur"]<1.6 and 0<=fit["angle_deg"]<=1.5 and
               min(vector(fit["gains"],2))>0.,"panel_final_fit")
    sufficient(6<=desk["regions"]<=24 and desk["samples"]>=120 and desk["sigma_px"]>0.
               and abs(desk["shift_y_px"])<.5 and 0<=desk["movement_deg"]<=1.5,"panel_registration")
    sufficient(135<z<4500 and dims[1]*cam["fx"]/z>=5. and roof["disparity_separation_px"]>0.,
               "panel_unresolved_width")
    scale=100.*desk["sigma_px"]*z/fb
    cond=vector(fit["conditional_sigma_pct"],4,positive=True)
    stress=[FACTOR*math.hypot(t,n*scale) for t,n in zip(cond,(1.,1.,1.,3.))]
    sufficient(np.allclose(vector(s["stress"],4,positive=True),stress,atol=1.e-6,rtol=0) and
               max(stress)<budget(z),"panel_uncertainty")
    position=quality["location"]
    sufficient(position["found"] is True and valid_proof(position),"no_verified_location")
    x,y,depth=vector(position["xyz_mm"],3)
    sufficient(depth>0 and math.isclose(cam["cx"]+cam["fx"]*x/depth,position["u"],abs_tol=1.e-5) and
               math.isclose(cam["cy"]+cam["fy"]*y/depth,position["v"],abs_tol=1.e-5),"panel_pixel")
    span=max(dims)
    sufficient(math.dist(position["xyz_mm"],expected["xyz_mm"])<=span and
               abs(z-expected["xyz_mm"][2])<=span,"panel_source_range")
    sufficient(math.isclose(common_region(position,expected,quality["shape"]),quality["overlap"],
                            abs_tol=1.e-7),"panel_overlap")
    return True


def accept(proposal,location,cam,shape,primary_reason):
    if not proposal.get("supported"):raise ValueError(proposal.get("reject","unsupported_panel"))
    if not location.get("found"):raise ValueError("no_verified_location")
    dims,model=pose(proposal,cam)
    position={k:v for k,v in location.items() if k!="ms"}
    quality=dict(policy=POLICY,method="panels",conditional=True,primary_reason=primary_reason,
                 panel=proposal,location=position,shape=list(shape),overlap=common_region(position,model,shape))
    verify(quality,dims,cam,model)
    return dict(dimensions_mm=dims,volume_cm3=math.prod(dims)*.001,quality=quality,**model)
