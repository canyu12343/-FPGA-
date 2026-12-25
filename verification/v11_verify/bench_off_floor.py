"""Synthetic geometry controls for an unobserved support. No camera operation.

Every optical centre is ray-cast separately. The supplied hardware-like codes
are noisy quantized intersections, not an execution of stereo RTL. This tests
only the solver and abstention, never camera or FPGA accuracy.
"""
from collections import Counter
import argparse
import time
from dev_pixels import cv2,np,require,RESULTS,sha,stamp,store,Path
from test_automatic import fixture, exposure
from udp_contest_v9 import DTYPE
from geometry_v11 import panels, measure
from geometry_v11.optics import evidence, native


def versions():
    src = Path(evidence.__file__).parent
    inputs = [Path(__file__), Path(__file__).with_name("test_automatic.py"),
              native.SOURCE,native.SO,src.parent/"joint/current.py"]
    inputs.extend(src.glob("*.py"))
    return {p.name:sha(p) for p in inputs}


def fixed():
    for i,(z,dims,angle) in enumerate([(550.,(152.,205.,118.),32.),(860.,(192.,332.,183.),18.),
            (1300.,(251.,393.,192.),15.),(2050.,(300.,392.,203.),10.),(2850.,(290.,419.,210.),8.)]):
        chart,box,col,code = fixture(z,*dims,np.deg2rad(angle))
        raw = np.zeros((8,480,640),DTYPE)
        for j,f in enumerate(raw):
            f["left"],f["right"],f["disp_q"],f["conf"] = exposure(col,code,j)
            f["raw_left"],f["raw_right"] = f["left"],f["right"]
        yield dict(kind="fixture",index=i),raw,chart.cam,np.asarray(box["dims"])


def make_scene(index,kind):
    """Vary yaw, distance, pitch, roll, texture, local noise and visibility."""
    rng = np.random.default_rng(135790+index)
    cam = dict(fx=614.,fy=614.,cx=322.,cy=228.,baseline_mm=30.2,d_cx=0.)
    roll = np.deg2rad(rng.uniform(-3.,3.))
    distance = [550.,1000.,2000.,2960.][index%4]
    near = distance<700.
    angle = rng.uniform(18.,70.)
    pitch = np.deg2rad(rng.uniform(22.,34.) if near else rng.uniform(7.,17.))
    long = rng.uniform(165.,258.) if near else rng.uniform(293.,457.)
    wide = long*rng.uniform(.32,.77)
    high = long*rng.uniform(.45,.90)
    elevation = rng.uniform(100.,215.) if near else rng.uniform(50.,290.)
    # Cabin tilt and lateral placement do not affect the physical shape.
    n = np.array([np.sin(roll)*np.cos(pitch),-np.cos(roll)*np.cos(pitch),-np.sin(pitch)])
    x = np.array([np.cos(roll),np.sin(roll),0.])
    z = np.cross(n,x)
    lateral = rng.uniform(-.065,.065)*distance
    center = lateral*x-elevation*n+z*np.sqrt(distance**2-lateral**2-elevation**2)
    if kind=="clipped":
        center += .51*distance*x
    if index%2==0:
        angle = 90.-angle
        long,wide = wide,long
    phi = np.deg2rad(angle)
    axes = np.stack([high*n,long*(-np.cos(phi)*x+np.sin(phi)*z),wide*(np.sin(phi)*x+np.cos(phi)*z)])
    origin = center-.5*axes.sum(0)
    v,u = np.indices((480,640))
    rays = panels.rays(np.column_stack((u.ravel(),v.ravel())),cam)
    rays_body = rays@axes.T/(axes*axes).sum(1)
    rays_body[abs(rays_body)<1.e-11]=1.e-11
    images = []
    for eye in (0,1):
        offset = np.array([cam["baseline_mm"]*eye,0.,0.])
        o = (offset-origin)@axes.T/(axes*axes).sum(1)
        a,b = -o/rays_body,(1.-o)/rays_body
        first,last = np.minimum(a,b),np.maximum(a,b)
        depth = first.max(1)
        visible = (depth>0.) & (depth<=last.min(1))
        faces = first.argmax(1)
        xyz = rays*depth[:,None]+offset
        if kind=="print":
            # Deliberately show a picture of a solid on a single flat card.
            # Its two images must shift with the *card* disparity.
            shift = eye*cam["fx"]*cam["baseline_mm"]/center[2]
            if eye:
                pic = cv2.remap(images[0],(u+shift).astype("f"),v.astype("f"),
                                 cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
                images.append(pic)
                continue
            depth[visible] = center[2]
        hue = np.array([199.,80.,154.])
        signal = 34.+2.*np.cos(.16*u.ravel())
        signal[visible] = hue[faces[visible]]
        # All markings are functions of surface position, not screen labels.
        tint = np.sin(xyz[:,0]/5.)*np.cos(xyz[:,1]/7.)
        ink = ((xyz[:,0]+.33*xyz[:,1])%53.<3.)
        signal[visible] += (6.*tint-17.*ink)[visible]
        if kind=="occluded":
            stripe = abs(u.ravel()-cam["cx"]+eye*cam["fx"]*cam["baseline_mm"]/(distance*.6))<33.
            signal[stripe] = 58.
            visible[stripe] = False
        im = cv2.GaussianBlur(signal.reshape(v.shape).astype("f"),(7,7),1.15)
        images.append(im)
        if not eye:
            code = np.where(visible,cam["fx"]*cam["baseline_mm"]/np.maximum(1.,depth),0.).reshape(v.shape)
    raw = np.zeros((8,480,640),DTYPE)
    for j,f in enumerate(raw):
        l,r,q,c = exposure(images,code,j+91*index)
        if kind=="moved" and j>=4:
            l,r = np.roll(l,21,axis=1),np.roll(r,21,axis=1)
        if kind=="single_eye":
            r = np.zeros_like(l)
        if kind=="invalid":
            q.fill(65535)
        f["raw_left"] = f["left"] = l
        f["raw_right"] = f["right"] = r
        f["disp_q"],f["conf"] = q,c
    return dict(kind=kind,index=index,distance_mm=distance),raw,cam,np.asarray([max(long,wide),min(long,wide),high])


def samples(number):
    yield from fixed()
    for i in range(number):
        yield make_scene(i,"independent")
    for kind in ("print","clipped","moved","invalid","single_eye","occluded"):
        for i in range(4):
            yield make_scene(i,kind)


def run(number):
    cv2.setNumThreads(1)
    require(native.connect() and 4<=number<=192,"build kernel or reduce test")
    source = versions()
    stats,found,why,rows = Counter(),Counter(),Counter(),[]
    start = time.monotonic()
    for meta,raw,cam,truth in samples(number):
        raw.flags.writeable = False
        key = meta["kind"]
        stats[key]+=1
        result = {}
        try:
            record = evidence.inspect(raw,cam)
            result = record.model
        except measure.NUMERIC as exc:
            result = dict(reason=str(exc))
        if "dims" in result:
            found[key]+=1
            error = 100.*(np.asarray(result["dims"])/truth-1.)
            rows.append(dict(**meta,measured=result["dims"],error_pct=error.tolist()))
        else:
            why[result["reason"]]+=1
            rows.append(dict(**meta,reason=result["reason"]))
        if len(rows)%10==0:
            print(len(rows),dict(found),round(time.monotonic()-start,1),flush=True)
    require(versions()==source,"version change")
    out = RESULTS/("no_floor_"+stamp()+".json")
    print(out.name,store(out,dict(sources=source,rows=rows,total=dict(stats),published=dict(found),
                                   synthetic=True,live=False,rtl=False,images_saved=False)))
    print(dict(stats),dict(found),why)
    require(found["fixture"]==5 and not any(found[k] for k in
            ("print","clipped","moved","invalid","single_eye","occluded")), "unreliable initialization")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--count",type=int,default=32)
    run(parser.parse_args().count)
