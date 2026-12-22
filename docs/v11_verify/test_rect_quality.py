"""Signed residual, coverage and non-interference for diagnostic optics."""
from concurrent.futures import Future
import zlib
from dev_pixels import np, cv2, require
from geometry_v11.studio import rect_quality as rq


def sample(dx,dy):
    rng = np.random.default_rng(716592)
    a = cv2.GaussianBlur(rng.integers(0,256,(480,640),dtype=np.uint8),(9,9),1.1)
    b = cv2.warpAffine(a,np.array([[1.,0.,-dx],[0.,1.,-dy]]),(640,480),flags=cv2.INTER_CUBIC)
    raw = np.zeros(a.shape,rq.DTYPE)
    raw["left"],raw["right"] = a,b
    raw["conf"],raw["disp_q"] = 194,round(64.*dx)
    raw.flags.writeable = False
    return raw


def run():
    cv2.setNumThreads(1)
    for dy in (-1.25,-.5,0.,.25,.7,1.5):
        data = sample(16.25,dy)
        before = zlib.crc32(data)
        q = rq.measure(data)
        require(q["status"]=="sample" and q["cells"]==24 and abs(q["signed_px"]-dy)<.07 and
                abs(q["median_px"]-abs(dy))<.07, "offset")
        require(before==zlib.crc32(data),"changed")
        print(dy,q["signed_px"],q["pairs"])
    for name in ["left","right","disp_q","conf"]:
        flat = data.copy()
        flat[name].fill(0)
        require(rq.measure(flat)["status"]=="sparse","published "+name)
    flat = data.copy()
    flat["conf"].fill(210)
    require(rq.measure(flat)["status"]=="sparse","filled point used")
    meta = dict(frame=dict(id=831,crc=before))
    item = dict(seconds=50.,raw=data.tobytes())
    watch = rq.Watch()
    try:
        require(watch.update(1,item,meta) is None,"premature")
        watch.pending.result(5)
        value = watch.update(1,dict(item,seconds=50.1),meta)
        require(value["id"]==831 and value["crc"]==before and value["lag_ms"]==100,"identity")
        require(watch.update(1,dict(item,seconds=52.),meta) is None,"stale")
        watch.pending.result(5)
        require(watch.update(2,dict(item,seconds=52.1),meta) is None,"old camera epoch")
        watch.pending.result(5)
        watch.reset()
        require(watch.update(2,item,dict(frame=dict(id=832,crc=before^1))) is None,"pre-gap")
        try:
            watch.pending.result(5)
            raise AssertionError("bad CRC accepted")
        except ValueError:
            pass
        require(watch.update(2,dict(item,seconds=50.1),meta) is None and
                watch.stats["failed"]==1 and watch.pending is None,"reported corrupt value")
        watch.pending = Future()
        require(watch.update(2,dict(item,seconds=51.),meta) is None and
                watch.update(2,dict(item,seconds=55.),meta) is None,"busy")
        watch.pending.cancel()
    finally:
        watch.close()
    print("PASS no frame data retained")


if __name__=="__main__":
    run()
