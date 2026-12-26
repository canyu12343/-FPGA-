"""Stage losses over one ordered interval of camera identities, not rate subtraction.

Only consider camera identifiers from the first to the last rendered input
inclusive. Window rates still include the two ends with no rendering. Never
use the endpoint crop to certify throughput. The serial bus can witness a
frame that never reached Ethernet, so we report that coverage independently.
"""
from collections import Counter


def account(received, analysed, rendered, both=None):
    ids = tuple(rendered)
    if not ids:
        raise ValueError("empty browser exposure set")
    first, last = ids[0], ids[-1]

    def offset(i):
        return (i-first) & 0xffffffff

    count = offset(last)+1
    # < 840 seconds at the highest anticipated frame rate, plus startup.
    if count>64000 or len(ids)>count or any(offset(i)>=offset(j) for i,j in zip(ids,ids[1:])):
        raise ValueError("non-monotonic camera IDs")

    def positions(exposures):
        return {index for item in exposures if (index:=offset(item))<count}

    rx, pc, draw = map(positions,(received,analysed,ids))
    if not draw<=pc<=rx or len(draw)!=len(ids):
        raise ValueError("missing input or computation for a rendered exposure")
    observed = positions(both) if both is not None else set()
    missing = Counter()
    run = longest = 0
    end = None
    for j in range(count):
        if j not in rx:
            missing["before_accept"]+=1
            missing["witnessed_absence"]+=j in observed
            run+=1
            if run>longest:
                longest=run
                end=(first+j)&0xffffffff
        else:
            run=0
            if j not in pc:
                missing["not_analysed"]+=1
            elif j not in draw:
                missing["not_presented"]+=1
    result=dict(first=first,last=last,span=count,accepted=len(rx),analysed=len(pc),drawn=len(draw),
                missing_before_accept=missing["before_accept"],
                skipped_analysis=missing["not_analysed"],skipped_render=missing["not_presented"],
                longest_receive_gap=longest,until_frame=end,
                uart_common=len(observed) if both is not None else None,
                uart_all=(len(observed)==count) if both is not None else None,
                uart_unreceived=missing["witnessed_absence"] if both is not None else None)
    if (result["missing_before_accept"]+result["skipped_analysis"]+result["skipped_render"]
            +result["drawn"]!=count):
        raise ValueError("ambiguous attrition")
    return result
