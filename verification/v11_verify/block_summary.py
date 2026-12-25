"""Observe OSC9 sequence gaps in RAM in front of the production E99 decoder.

Only this receiver binds the local port. No sends, packet files, images or
machine identifiers. The missing indices do not prove where a loss happened.
The receiver validates all packets as usual; nothing is corrected here.
"""
from collections import Counter,OrderedDict
from pathlib import Path
import argparse,hashlib,threading,time
from dev_pixels import RESULTS,require,np,store,stamp,sha
from geometry_v11 import grid_cache,isolated_input
from geometry_v11.quality import metric_wire as wire

SIZE=1600
BATCH=np.dtype(dict(names=("length","peer","magic","frame","index"),
       formats=("<u4","<u4",">u4",">u4",">u2"),
       offsets=(8,12,16,20,24),itemsize=wire.mi.STRIDE))


def repairable(indices,lanes,depth=32):
    groups=(indices//(lanes*depth))*lanes+indices%lanes
    return len(groups)==len(np.unique(groups))


class Statistics:
    def __init__(self):
        self.ring=OrderedDict()
        self.last=None
        self.bursts=Counter()
        self.count=Counter()
        self.lost=Counter()
        self.stripes=Counter()
        self.changes=0

    def add(self,numbers,indices):
        if not len(numbers): return
        changes=np.flatnonzero(numbers[1:]!=numbers[:-1])+1
        for i,k in zip([0,*changes],[*changes,len(numbers)],strict=True):
            seq=int(numbers[i])
            if seq not in self.ring:
                if self.last is not None:
                    step=(seq-self.last)&0xffffffff
                    if step>=1<<31:
                        self.count["late_blocks"]+=int(k-i)
                        continue
                    self.count["skipped_numbers"]+=step-1
                self.last=seq
                self.ring[seq]=np.zeros(SIZE,"u2")
                if len(self.ring)>3:
                    _,t=self.ring.popitem(last=False)
                    if self.changes:self.take(t)
                    self.changes+=1
            ids=indices[i:k]
            np.add.at(self.ring[seq],ids,1)

    def take(self,t):
        self.count["interior_frames"]+=1
        self.count["duplicates"]+=int(np.maximum(t.astype(int)-1,0).sum())
        if t.min():return
        missing=np.flatnonzero(t==0)
        self.count["incomplete"]+=1
        self.count["missing_packets"]+=len(missing)
        self.lost[len(missing)]+=1
        self.count["first_missing"]+=int(not t[0])
        self.count["terminal_missing"]+=int(not t[-1])
        for group in np.split(missing,np.flatnonzero(np.diff(missing)!=1)+1):
            self.bursts[len(group)]+=1
        for lanes in (1,2,4,8,16,32,64):
            if repairable(missing,lanes):self.stripes[lanes]+=1

    def finish(self):
        while len(self.ring)>1:
            _,t=self.ring.popitem(last=False)
            if self.changes:self.take(t)
            self.changes+=1
        return dict(frames=dict(self.count),missing_per_frame=dict(self.lost),
            gap_length=dict(self.bursts),recoverable_if_all_parity_arrives=dict(self.stripes))


class Tap(wire.Source):
    def accept(self,n):
        block=np.frombuffer(self.raw,dtype=BATCH,count=n)
        ok=((block["peer"]==1)&(block["length"]==1440)&
            (block["magic"]==0x4f534339)&(block["index"]<SIZE))
        self.index.count["unrecognized"]+=int(n-ok.sum())
        self.index.add(block["frame"][ok],block["index"][ok])
        super().accept(n)


def test():
    stats=Statistics()
    for i in range(7):
        idx=np.arange(SIZE)
        if i==1:idx=idx[idx!=200]
        if i==2:idx=idx[2:]
        if i==3:idx=idx[:-7]
        if i==4:idx=np.r_[idx[1:],0]
        if i==5:idx=np.r_[idx,13]
        for row in np.array_split(idx,41):
            stats.add(np.full(len(row),(0xfffffffd+i)&0xffffffff),row)
    v=stats.finish()
    require(v["frames"]["interior_frames"]==5 and v["frames"]["incomplete"]==3 and
            v["frames"]["duplicates"]==1 and v["frames"]["skipped_numbers"]==0 and
            v["gap_length"]=={1:1,2:1,7:1} and v["recoverable_if_all_parity_arrives"][2]==2,
            "accounting")
    print("PASS boundaries, wrap, duplicates, reorder and burst length",flush=True)


def run(seconds):
    from live_binding import current
    _,geom,grid=current()
    require(geom.wire.epoch==99 and 5<=seconds<=1200,"E99 and bounded duration")
    source=Tap(geom.wire,grid,hashlib.sha256(grid).hexdigest())
    source.index=Statistics()
    source.dec.rows=grid_cache.Plan(grid).check
    stop=threading.Event()
    with isolated_input.bound_socket() as sock:
        worker=threading.Thread(target=source.run,args=(sock,stop),daemon=True)
        worker.start()
        start=time.perf_counter()
        last=start
        try:
            while time.perf_counter()-start<seconds and worker.is_alive():
                now=time.perf_counter()
                if now-last>=60:
                    print(round(now-start,1),source.dec.validated,dict(source.index.count),flush=True)
                    last=now
                if now-start>6:require(source.dec.validated>0,"no E99 stream")
                time.sleep(.35)
        finally:
            stop.set()
            worker.join(4.)
    require(not worker.is_alive() and not source.failure,"reader failed")
    stats=source.index.finish()
    data=dict(statistics=stats,source=sha(Path(__file__)),duration=time.perf_counter()-start,
        counts=dict(source.dec.counts),valid=source.dec.validated,peak=source.high_water,
        max_lag_ms=source.max_delay*1e3,profile=99,detail=source.details(),
        wire=wire.version(),images=False,correction=False)
    out=RESULTS/("sequence_"+stamp()+".json")
    print(out.name,store(out,data),stats,source.dec.validated)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seconds",type=int)
    flags=p.parse_args()
    test()
    if flags.seconds:run(flags.seconds)
