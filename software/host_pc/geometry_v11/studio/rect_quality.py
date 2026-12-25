"""Sparse vertical residuals on *rectified* OSC9 images. Telemetry only.

The search starts at the hardware Q6 match. A cycle and patch check reject
mismatches. Observability is conditional on texture and on this search basin.
No point, displacement or aggregate is used to infer depths or change calibration.
"""
from collections import Counter
import time
import zlib
import numpy as np
import cv2
from udp_contest_v9 import DTYPE, reliable

COLS, ROWS = 6, 4


def displacement(points, a, b, predicted):
    return cv2.calcOpticalFlowPyrLK(a, b, points.copy(), predicted.copy(),
            winSize=(15,15), maxLevel=0, criteria=(3,24,.005),
            flags=cv2.OPTFLOW_USE_INITIAL_FLOW, minEigThreshold=.00005)


def measure(pixels):
    if pixels.dtype!=DTYPE or pixels.shape!=(480,640):
        raise ValueError("unexpected frame")
    l = np.ascontiguousarray(pixels["left"])
    r = np.ascontiguousarray(pixels["right"])
    q,c = pixels["disp_q"],pixels["conf"]
    # Demand native stereo, exclude fills. Do not select using vertical error.
    valid = reliable(q,c)&((c&0xc0)==0xc0)
    valid[:10] = valid[-10:] = False
    valid[:,:10] = valid[:,-10:] = False
    samples = cv2.goodFeaturesToTrack(l,1152,.005,10,mask=valid.view("u1"),blockSize=7)
    total = 0 if samples is None else len(samples)
    stats = dict(status="sparse", features=total, pairs=0, cells=0)
    if total < 12:
        return stats
    pts = samples.reshape(-1,2)
    x,y = pts.astype("i").T
    guess = pts.copy()
    guess[:,0] -= q[y,x].astype("f")/64.
    chosen = (guess[:,0]>=10.)&(guess[:,0]<630.)
    pts,guess = pts[chosen],guess[chosen]
    if len(pts)<12:
        return stats
    right,good,err = displacement(pts,l,r,guess)
    right[~good.ravel().astype(bool)] = guess[~good.ravel().astype(bool)]
    back,again,rev = displacement(right,r,l,pts)
    keep = ((good.ravel()!=0)&(again.ravel()!=0)&(np.linalg.norm(back-pts,axis=1)<.35)&
            (abs(right[:,0]-guess[:,0])<2.5)&(abs(right[:,1]-guess[:,1])<5.)&
            (right[:,0]>=9.)&(right[:,0]<631.)&(right[:,1]>=9.)&(right[:,1]<471.)&
            (err.ravel()<24.)&(rev.ravel()<24.)&np.isfinite(right).all(1))
    ydiff = (pts[keep,1]-right[keep,1]).astype(float)
    tiles = np.floor(pts[keep]*[COLS/640.,ROWS/480.]).astype("i")
    index = tiles[:,0]+COLS*tiles[:,1]
    stats["pairs"] = len(ydiff)
    cells = []
    for n in range(COLS*ROWS):
        dy = ydiff[index==n]
        cells.append(None if len(dy)<3 else round(float(np.median(dy)),3))
    support = sum(x is not None for x in cells)
    stats.update(cells=support,grid=cells)
    if len(ydiff)<12 or support<3:
        return stats
    stats.update(status="sample", signed_px=round(float(np.median(ydiff)),3),
                 median_px=round(float(np.median(abs(ydiff))),3),
                 p90_px=round(float(np.percentile(abs(ydiff),90)),3))
    return stats


class Watch:
    """Single slot. No backlog, no history after a gap, no stale precision."""
    interval = .6
    expiry = 1.3

    def __init__(self):
        from concurrent.futures import ThreadPoolExecutor
        self.pool = ThreadPoolExecutor(max_workers=1,thread_name_prefix="optical")
        self.stats = Counter()
        self.pending = None
        self.reset()

    def reset(self):
        self.serial = getattr(self,"serial",0)+1
        self.last_try = -1.e6
        self.item = None
        self.generation = None

    @staticmethod
    def read(serial, t, frame_id, crc, raw):
        if len(raw)!=640*480*7 or zlib.crc32(raw)!=crc:
            raise ValueError("unbound")
        out = measure(np.frombuffer(raw,DTYPE).reshape(480,640))
        return serial,t,dict(out,id=frame_id,crc=crc)

    def update(self, generation, f, meta):
        now = f["seconds"]
        if generation!=self.generation:
            self.reset()
            self.generation = generation
        if self.pending and self.pending.done():
            try:
                serial,t,value = self.pending.result()
                if serial==self.serial:
                    self.item = t,value
                    self.stats[value["status"]]+=1
            except Exception:
                self.stats["failed"]+=1
                self.item = None
            self.pending = None
        if self.pending is None and now-self.last_try>=self.interval:
            fr = meta["frame"]
            self.pending = self.pool.submit(self.read,self.serial,now,fr["id"],fr["crc"],f["raw"])
            self.last_try = now
        if self.item:
            t,value = self.item
            lag = now-t
            if 0<=lag<=self.expiry:
                return dict(value,lag_ms=round(lag*1000))
        return None

    def close(self):
        self.pool.shutdown(wait=True,cancel_futures=True)
        self.reset()
