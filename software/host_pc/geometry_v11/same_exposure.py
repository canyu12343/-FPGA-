"""A second, stricter Q6 mask can seed a new fit only after a localized failure.

Never replace a primary model. Retain the original proposal and refusal if
the second fit fails. No history, inferred depth, labels or camera files.
"""
import time
from . import measure as m,table_native,support_views,recovery_policy as policy
from .panels import need


def review(f,geom):
    start=time.perf_counter()
    data=m.planes(f)
    first=m.solve(f,geom,"live_model",data)
    reason=first.get("primary_reason",first.get("reason"))
    if (first.get("box") or first.get("error") or reason!="no_supported_fit" or
            table_native.LIB is None):return first
    # The primary may report a fallback front surface. Never allow that
    # observation to become a cuboid without a new, complete stereo fit.
    pin=m.identity(f)
    need(first["frame"]==pin,"source_mismatch")
    geom.identity(f)
    cert=f["certificate"]
    need(cert["loc_ok"] and not cert["loc_error"] and not m.describe(f)["dim"],"lost_evidence")
    backup=support_views.trial(data,m.camera(geom),"quality")
    chosen,tag=policy.decide(dict(first,reason=reason),lambda k:backup,"rescue")
    info=dict(original=reason,selected=tag,secondary=backup.get("reason"),kept=backup["pixels"])
    took=1.e3*(time.perf_counter()-start)
    if tag=="native":return dict(first,support=info,ms=took)
    need(chosen is backup and chosen.get("box") and chosen["surface"]["found"] and
         m.identity(f)==pin and not chosen["box"]["accuracy_verified"],"unverified_recovery")
    return dict(chosen,support=info,frame=pin,method="live_model",ms=took,accuracy_verified=False,
                single_frame=True,inherited_dimensions=False)
