"""Localize stalls between two displayed exposures, without aligning camera clock origins.

The first and last displayed exposures define the transition set. Do not use
these diagnostics in place of fixed-window, edge-inclusive acceptance tests.
"""
from collections import Counter
from math import isfinite
import numpy as np

MASK32 = (1 << 32)-1
MASK64 = (1 << 64)-1


def quantiles(data):
    return np.percentile(data, [50,95,99,100]).round(3).tolist()


def ordered(rows, label):
    values = {}
    previous = None
    for index,row in enumerate(rows):
        t, ident, *_ = row
        if not isfinite(t) or not isinstance(ident,int) or not 0<=ident<=MASK32 or ident in values:
            raise ValueError("bad "+label+" identity")
        if previous and (t<previous[0] or not 0<((ident-previous[1])&MASK32)<(1<<31)):
            raise ValueError("nonmonotonic "+label)
        previous = (t,ident)
        values[ident]=(index,row)
    return values


def explain(trace, view, draw_seconds, uncertainty_ms, expected=None):
    """Decompose display spacing into sensor interval and changes of three delays."""
    if trace["frequency_hz"]!=27000000 or not isfinite(uncertainty_ms) or not 0<=uncertainty_ms<=21:
        raise ValueError("unqualified timebase")
    hits = ordered(trace["rx"],"rx")
    jobs = ordered(trace["analysed"],"analysis")
    drawn = ordered(list(zip(draw_seconds,view["ids"],view["keys"],strict=True)),"browser")
    if len(drawn)<2 or not drawn.keys()<=jobs.keys()<=hits.keys():
        raise ValueError("unmatched work")
    previous=None
    rows=[]
    compute_ms=[]
    to_ui_ms=[]
    for ident,(_, (t,_,key)) in drawn.items():
        accepted,(rx,_,tick,crc,*_)=hits[ident]
        analysed,(pc,_)=jobs[ident]
        if not (isinstance(tick,int) and 0<=tick<=MASK64 and rx<=pc<=t+uncertainty_ms*.001 and
                key=="%08x-%016x-%08x"%(ident,tick,crc)):
            raise ValueError("invalid stamped event")
        compute_ms.append(1000.*(pc-rx))
        to_ui_ms.append(1000.*(t-pc))
        if previous is not None:
            last,ip,jp,t0,r0,p0,clock=previous
            dt=(tick-clock)&MASK64
            span=(ident-last)&MASK32
            received=accepted-ip
            completed=analysed-jp
            if not (0<dt<1<<63 and 0<completed<=received<=span<=64000):
                raise ValueError("counter reset within draw transition")
            camera=dt/27000.
            deliver=(rx-r0)*1000.
            work=(pc-p0)*1000.
            present=(t-t0)*1000.
            rows.append((present,camera,deliver-camera,work-deliver,present-work,
                         span-received,received-completed,completed-1,last,ident))
        previous=ident,accepted,analysed,t,rx,pc,tick
    holes=[sum(r[i] for r in rows) for i in (5,6,7)]
    if expected is not None:
        recorded=[expected[x] for x in ("missing_before_accept","skipped_analysis","skipped_render")]
        if holes!=recorded or expected["drawn"]!=len(drawn) or expected["span"]!=sum(holes)+len(drawn):
            raise ValueError("transition count does not reconcile")
    # Leave the signed terms alone. A negative value means catching up.
    # A displayed-frame gap is not the processing latency for the last frame.
    worst=max(rows,key=lambda row:row[0])
    def details(row):
        return dict(gap_ms=round(row[0],3),camera_ms=round(row[1],3),
                    arrival_excess_ms=round(row[2],3),compute_change_ms=round(row[3],3),
                    render_change_ms=round(row[4],3),unreceived=row[5],
                    unanalysed=row[6],unrendered=row[7],between=[row[8],row[9]])
    missed=Counter()
    for gap,_,_,_,_,a,b,c,*_ in rows:
        if gap<=100.:
            continue
        # These categories describe association, not the cause of a stall.
        missed["with_rx_gap" if a else "after_receive" if b or c else "no_skipped_ids"]+=1
    return dict(displayed=len(drawn),interior_transitions=len(rows),
                all_holes=dict(unreceived=holes[0],unanalysed=holes[1],unrendered=holes[2]),
                stalls_over_100ms=dict(missed),worst=details(worst),
                quantiles_ms=dict(rx_to_analysis=quantiles(compute_ms),
                                  analysis_to_browser=quantiles(to_ui_ms),
                                  between_draws=quantiles([r[0] for r in rows])),
                edge_windows=False,clock_error_bound_ms=round(uncertainty_ms,4),
                physical_latency_measured=False)
