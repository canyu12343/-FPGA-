"""Correlate per-interface driver counters, missing OSC9 blocks and raw frame IDs.

This diagnostic uses exactly the workstation receiver. No network changes
and no pixel or packet log. The driver's clock is not synchronized with
the socket clock, so counter correlation alone is not proof of causality.
"""
from live_binding import mi,store,get,sha,Path,time,threading,require
from transport_stats import Cable
import transport_stats,workstation,argparse,itertools


class Gaps(mi.MetricDecoder):
    def __init__(self,*args):
        super().__init__(*args)
        self.first=None
        self.prev=None
        self.gaps=[]
        self.partial=[]

    def _reject(self,key):
        if self.current is not None and self.pieces and len(self.partial)<512:
            lost=[i for i,x in enumerate(self.pieces) if x is None]
            runs=[[a[0],len(a)] for _,seq in itertools.groupby(enumerate(lost),lambda p:p[1]-p[0])
                   for a in [[n for _,n in seq]]]
            self.partial.append(dict(at=time.perf_counter(),seq=self.current,reason=key,missing=len(lost),
                terminal_missing=self.terminal is None,runs=runs,started=self.t0))
        super()._reject(key)

    def push(self,*args,**kw):
        f=super().push(*args,**kw)
        if f is not None:
            curr=dict(seq=f["frame_id"],t=f["seconds"],tick=str(f["certificate"]["tick"]))
            if self.first is None:self.first=curr
            if self.prev:
                a=self.prev
                df=(curr["seq"]-a["seq"])&0xffffffff
                dt=(int(curr["tick"])-int(a["tick"]))&0xffffffffffffffff
                if df!=1 or dt>1350000 or curr["t"]-a["t"]>.050:
                    self.gaps.append(dict(before=a["seq"],seq=curr["seq"],delta=df,
                        t=curr["t"],sensor_ms=dt/27000.,wall_ms=(curr["t"]-a["t"])*1000.))
            self.prev=curr
        return f


def sample(index,seats,done,errors):
    try:
        cable=Cable(index)
        while not done.is_set():
            seats.append(cable.read())
            done.wait(.2)
        seats.append(cable.read())
    except Exception as e:errors.append(str(e))


def report(dec,snapshots):
    first,last=dec.first,dec.prev
    require(first and last and len(snapshots)>=2,"no observations")
    covered=[x for x in snapshots if first["t"]<=x["t"]<=last["t"]]
    require(len(covered)>1,"short interval")
    changes=[]
    for a,b in zip(covered,covered[1:]):
        if a["drops"]!=b["drops"] or a["errors"]!=b["errors"]:
            changes.append(dict(t=b["t"],from_t=a["t"],drops=b["drops"]-a["drops"],errors=b["errors"]-a["errors"]))
    totals={k:covered[-1][k]-covered[0][k] for k in ("rx","octets","errors","drops","t")}
    require(min(totals.values())>=0,"link reset")
    span=(last["seq"]-first["seq"])&0xffffffff
    partial=[p for p in dec.partial if 0<((p["seq"]-first["seq"])&0xffffffff)<span]
    adjacent=sum(any(c["from_t"]-.5<row["at"]<c["t"]+.5 for c in changes) for row in partial)
    # Hypothetical XOR across columns of the packet index matrix.
    # Recovery would also require a verified terminal and intact parity.
    model={}
    for w in [8,16,32,64,96]:
        def recoverable(p):
            ix=[j%w for i,n in p["runs"] for j in range(i,i+n)]
            return p["reason"]=="incomplete" and len(set(ix))==len(ix)
        model[w]=sum(recoverable(p) for p in partial)
    elapsed=((int(last["tick"])-int(first["tick"]))&0xffffffffffffffff)/27000000.
    return dict(first=first,last=last,expected=span+1,observed=dec.validated,
         missing=span+1-dec.validated,hardware_hz=span/elapsed,partial=len(partial),
         cooccurrence=adjacent,losses=[p["missing"] for p in partial],optimistic_parity=model,
         counters=totals,rx_hz=(dec.validated-1)/(last["t"]-first["t"]),changes=changes)


def run(index,seconds):
    Cable(index).read()
    require(10<=seconds<=3600,"duration")
    ts,faults,done=[],[],threading.Event()
    worker=threading.Thread(target=sample,args=(index,ts,done,faults))
    worker.start()
    try:
        dest,decoder=workstation.serve(seconds=seconds,monitor=Gaps)
    finally:
        done.set()
        worker.join(10.)
    require(not faults and not worker.is_alive(),"counter failure")
    audit=report(decoder,ts)
    data=store(dest/"wire_counts.json",dict(packets=decoder.partial,gaps=decoder.gaps,samples=ts))
    store(dest/"wire_report.json",dict(audit,source=data,station=sha(dest/"summary.json"),
        reader=sha(Path(__file__).with_name("live_binding.py")),code=sha(Path(__file__)),
        cable=sha(Path(transport_stats.__file__))))
    print("LINK",{k:v for k,v in audit.items() if k not in ("changes","first","last")})


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--interface",type=int,required=True)
    cli.add_argument("--seconds",type=int,default=180)
    a=cli.parse_args()
    run(a.interface,a.seconds)
