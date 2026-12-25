"""Runtime and ledger contract for automatic current-exposure desk results."""
import math
from . import bench_monitor,desk_contrast,measure as m,warm_bench
from .panels import need

ENGINE="desk_verified_v2"


def valid(value):
    try:
        if (value["desk_engine"]!=ENGINE or value["associated"] is not True or
                value["inherited_dimensions"] is not False or value["accuracy_verified"] is not False):
            return False
        current=value["frame"]
        previous=value["associated_frame"]
        source=value["pose_source"]
        empty=value["empty"]
        gap,delta=warm_bench.interval(previous,current)
        if gap>30 or delta>warm_bench.CLOCK:return False
        if warm_bench.interval(empty,previous)[1]>=180*warm_bench.CLOCK:return False
        if warm_bench.interval(empty,current)[1]>180*warm_bench.CLOCK:return False
        if value["route"]=="cold":
            if source!=current or value["fit"]!="outline":return False
        else:
            if value["route"] not in ("velocity","descriptor","pose_reset"):return False
            if value["fit"]!="rich" or (value["route"]=="pose_reset")!=(gap>1):return False
            if warm_bench.interval(source,current)[1]>50*warm_bench.CLOCK:return False
            warm_bench.interval(empty,source)
            if source!=previous:warm_bench.interval(source,previous)
        d=value["depth_proof"]
        evidence=value["solid"]
        if not (d["cells"]==value["verified_cells"] and 4<=d["cells"]<=9 and
                d["trusted"]>=d["agree"]>=4 and d["trusted"]>=24 and
                math.isfinite(d["median_px"]) and d["median_px"]>=0.):return False
        if value["fit"]!="outline" and d.get("basis","native")!="native":return False
        return bool(bench_monitor.confirmed(evidence) and desk_contrast.validated(d,evidence))
    except (TypeError,KeyError,ValueError,OverflowError):return False


def measure(reader,f):
    previous=dict(reader.association.last)
    value=reader.read(f)
    need(value["frame"]==m.identity(f) and value["empty"]==reader.origin,"wrong_frame")
    if not value.get("box"):
        return dict(box=None,reason=value["reason"],desk_engine=ENGINE)
    proof=value["depth_proof"]
    result=dict(box=value["box"],frame=value["frame"],empty=value["empty"],
        depth_proof=proof,verified_cells=proof["cells"],solid=value["solid"],fit=value["fit"],
        route=value["route"],reason="desk_measured",associated=value["associated"],
        associated_frame=previous,pose_source=value["source_frame"],desk_engine=ENGINE,
        single_frame=False,inherited_dimensions=value["inherited_dimensions"],
        accuracy_verified=value["accuracy_verified"])
    need(valid(result),"unverified_record")
    return result


def copy_to(ledger,result):
    if not valid(result):raise ValueError("missing_desk_proof")
    for k in ("desk_engine","route","fit","associated","associated_frame","pose_source",
              "inherited_dimensions","accuracy_verified","depth_proof"):
        ledger[k]=result[k]
