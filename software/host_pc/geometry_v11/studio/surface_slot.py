"""Select a real FPGA XYZ8 record on a detected, binocularly visible surface.

A current plane or a currently tracked cuboid proposes a polygon. The selected
coordinate is one unmodified metric record in the E99 payload. A fit, a CCL
centroid, an earlier frame and an image-only estimate can never supply XYZ.
"""
import zlib
import numpy as np
from .. import measure
from ..quality import cloud_profile as xyz
from . import tracking


def project(points, cam, eye):
    u, v, z = points.T
    return np.column_stack(((u - eye*cam["baseline_mm"])*cam["fx"]/z +
                            cam["cx"] - eye*cam["d_cx"], v*cam["fy"]/z + cam["cy"]))


def signed_edges(poly):
    diff = np.roll(poly, -1, axis=0) - poly
    normal = diff[:, ::-1] * [-1., 1.]
    nn = np.linalg.norm(normal, axis=1)
    if np.any(nn < 1.):
        raise ValueError("small_face")
    normal /= nn[:, None]
    offset = np.sum(poly * normal, axis=1)
    sign = np.sign(np.sum(poly.mean(0)*normal[0])-offset[0])
    return sign * normal, sign * offset


def faces(corners, cam):
    """Test visibility from both pinholes, then order by smaller projected inradius."""
    c = np.asarray(corners, float)
    if c.shape not in ((4,3), (8,3)) or not np.isfinite(c).all() or c[:,2].min() <= 0.:
        raise ValueError("invalid_surface")
    choices = [[0,1,2,3]] if len(c)==4 else [
        [i,i^a,i^a^b,i^b] for a,b,k in ((1,2,4),(2,4,1),(4,1,2)) for i in (0,k)]
    observers = np.array([[0.,0.,0.],[cam["baseline_mm"],0.,0.]])
    valid = []
    center = c.mean(0)
    for ids in choices:
        pts = c[ids]
        n = np.cross(pts[1]-pts[0], pts[-1]-pts[0])
        norm = np.linalg.norm(n)
        if not norm > 1.e-5:
            continue
        n /= norm
        mid = pts.mean(0)
        if len(c)==8:
            if (mid-center) @ n < 0.:
                n = -n
            # A convex solid presents the face to both cameras only on this side.
            if np.min((observers-mid) @ n) <= 0.:
                continue
        if abs(mid @ n) < .08*np.linalg.norm(mid) or np.max(abs((pts-mid)@n)) > .25:
            continue
        radii, boundaries = [], []
        for eye in (0,1):
            p = project(pts,cam,eye)
            uv = project(mid[None,:],cam,eye)[0]
            try:
                inward, d = signed_edges(p)
            except ValueError:
                break
            radius = np.min(inward@uv-d)
            if (radius<9. or p.min()<2. or p[:,0].max()>637. or p[:,1].max()>477. or
                    (inward@p.T-d[:,None]).min() < -1.e-6):
                break
            radii.append(radius)
            boundaries.append((inward,d,uv))
        if len(radii)==2:
            valid.append((min(radii),ids,boundaries,n/(n@mid)))
    return sorted(valid, key=lambda x: -x[0])


def details(cloud, ordinal, q, c, constants):
    """Recompute the single selected record, independent of the whole-frame receiver."""
    rec = cloud[ordinal]
    sequence = int(rec["slot"])
    if sequence >= 192 or sequence//24 != ordinal%8 or sequence%24 not in (3,9,15,21):
        raise ValueError("slot_address")
    y,x = divmod((ordinal//8)*192+sequence,640)
    flags = int(rec["conf"])
    disp = int(q[y,x])
    if (int(c[y,x])!=flags or flags & 0xd3 != 0xc3 or not 128<=disp<6144):
        raise ValueError("slot_pixel")
    step, origin_x, origin_y, fb = map(int,constants)
    values = [int(rec[k]) for k in ("x","y","z")]
    nums = (step*x-origin_x,step*y-origin_y,fb)
    checks = [(-1 if v<0 else 1)*((abs(v)+128*disp)//(256*disp)) for v in nums]
    if checks != values:
        raise ValueError("slot_coordinate")
    return dict(ordinal=int(ordinal),packet=int(ordinal)//8,slot=sequence,uv=[x,y],
                right=[x-disp/64., y],q6=disp,flags=flags,xyz_mm=[v*.25 for v in values])


def choose(q, c, payload, cam, corners):
    """Return the observed front-surface sample nearest the centre with stereo support.

    The geometry test uses the spread over a patch. The numerical point itself
    always comes from the packet, even when the fitted plane is more precise.
    """
    candidates = faces(corners,cam)
    if not candidates:
        raise ValueError("not_binocular")
    if len(payload) != xyz.SIZE or q.shape!=c.shape or q.shape!=(480,640):
        raise ValueError("bad_cloud_extent")
    records = np.frombuffer(payload,xyz.POINT)
    for radius,ids,edges,n in candidates:
        cx,cy = edges[0][2]
        # A dense local disk at VGA. Only read the few packet groups spanning it.
        extent = min(40.,max(radius*.80,17.))
        lo = max(0,int(cy-extent)*640//24)
        hi = min(len(records),(int(cy+extent)+1)*640//24+1)
        rows = records[lo:hi]
        valid = (rows["slot"]<192) & ((rows["conf"]&0xd3)==0xc3)
        ordinal = np.flatnonzero(valid) + lo
        y,x = np.divmod((ordinal//8)*192+records["slot"][ordinal],640)
        r2 = (x-cx)**2+(y-cy)**2
        take = np.flatnonzero(r2<extent**2)
        if len(take) < 8:
            continue
        x,y,r2,ordinal = [a[take] for a in (x,y,r2,ordinal)]
        code = q[y,x]
        disp = code / 64.
        both = []
        for eye,(inward,d,_) in enumerate(edges):
            both.append(np.min(inward@np.vstack((x-eye*disp,y))-d[:,None],axis=0))
        margin = np.minimum(*both)
        clean = (margin>=4.)&(code>=128)&(code<6144)&(records["conf"][ordinal]==c[y,x])
        if clean.sum()<8:
            continue
        pred = cam["fx"]*cam["baseline_mm"]*(n[0]*(x-cam["cx"])/cam["fx"] +
                n[1]*(y-cam["cy"])/cam["fy"] + n[2]) + cam["d_cx"]
        # The allowable discrepancy is bounded in both pixel and relative units.
        diff = disp - pred
        trusted = clean & (np.abs(diff) <= np.clip(.03*pred, .24, .45))
        support = int(trusted.sum())
        if support<8 or support<.68*clean.sum():
            continue
        quadrants = (x>cx).astype(int) + 2*(y>cy).astype(int)
        if np.count_nonzero(np.bincount(quadrants[trusted],minlength=4)) < 3:
            continue
        typical = float(np.median(diff[trusted]))
        spread = float(np.median(np.abs(diff[trusted] - typical)))
        tolerance = np.clip(.0125*pred,.08,.24)
        if abs(typical) > np.median(tolerance[trusted]) or spread>.16:
            continue
        allow = (trusted & (margin >= min(.42*radius,12.)) &
                 (np.abs(diff)<=tolerance) & (np.abs(diff-typical)<=np.minimum(.125,tolerance)))
        slots = np.flatnonzero(allow)
        if len(slots)<2:
            continue
        # A fixed preference for central samples discourages jumping to other faces.
        score = r2[slots]/(extent*extent) + .06*((diff[slots]-typical)/tolerance[slots])**2
        win = int(slots[score.argmin()])
        point = details(records,int(ordinal[win]),q,c,xyz.coefficients(cam))
        return dict(point,face=ids,clearance_px=float(margin[win]),support=support,
                    considered=int(clean.sum()),residual_px=float(diff[win]),
                    median_px=typical,spread_px=spread)
    raise ValueError("no_supported_slot")


def current(f, meta, detection, data):
    """Only the real E99 receiver calls this. Never reuse a point across frames."""
    try:
        tracking.allowed(meta)
        frame = meta["frame"]
        if not (meta.get("live") and meta.get("origin")=="hardware" and
                meta.get("confidence_layout")=="axes_r4_q6_v11" and
                frame["epoch"]==99 and measure.identity(f)==frame):
            raise ValueError("surface_source")
        solid = meta.get("solid",{})
        if solid.get("state")=="live":
            box = solid["box"]
            if (not box.get("fresh") or solid["frame"]!=frame["id"] or
                    solid["crc"]!=frame["crc"] or solid["support"]<2):
                raise ValueError("old_surface")
            obj, source = box, "box"
        elif detection.get("stable") and detection.get("plane") and detection.get("votes",0)>=3:
            obj, source = detection["plane"], "plane"
        else:
            raise ValueError("no_current_surface")
        if zlib.crc32(f["xyz8"])!=f["xyz_crc"]:
            raise ValueError("changed_cloud")
        point = choose(data[2],data[3],f["xyz8"],meta["cam"],obj["corners"])
        return dict(available=True,source=source,record=point,token=frame.copy(),
                    cloud_crc=f["xyz_crc"])
    except measure.NUMERIC as exc:
        return dict(available=False,reason=str(exc)[:72])
