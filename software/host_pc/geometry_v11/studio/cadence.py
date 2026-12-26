"""Actual 27 MHz time intervals. A sensor rate is never inferred from the GUI or FPS.

Only the validated live station can select the faster class. Rate 30 is the
original OSC9 contract. Its thresholds stay unchanged. High-rate sessions
also require a matching HREF period on both cameras in each certificate.
"""
import math

from udp_contest_v9 import CLOCK
from .. import measure, stationary, capture_scope
from ..panels import need


def weak_eye(left, right):
    """Same raw centre samples as check_signal. Bit 0 left, bit 1 right.

    The historical 'dark' bit tests max(left, right) for a shared preview
    curve. One good camera is insufficient for binocular range. Test each
    channel independently without changing any recorded raw light flags.
    """
    return (int(not (math.isfinite(left) and 33 <= left <= 255))
            | (int(not (math.isfinite(right) and 33 <= right <= 255)) << 1))


def binocular(desc):
    return not (desc["dark"] or desc["dim"] or desc.get("weak_eye")
                or ("luma" in desc and weak_eye(*desc["luma"])))


def speed(geom):
    value=getattr(geom,"capture_class",30)
    need(value in (30,42) and (value==30 or geom.wire.epoch==99),"camera_rate")
    return value


def line_ok(c):
    return all(1302<=c.get(k,0)<=1310 for k in ("line_l","line_r"))


def certify(cert,kind):
    if kind==42:
        need(line_ok(cert),"camera_line_clock")
    else:
        need(kind==30 and not line_ok(cert),"camera_rate")


def interval(ticks,n,kind,lo=.025,hi=.045):
    if not 0<n<1<<31:return False
    if kind==42:
        # Nominal 642511.837 ticks. Permit limited VTS corrections,
        # retaining a gap between the two station profiles.
        return .02335*CLOCK*n<ticks<.02425*CLOCK*n
    return kind==30 and lo*CLOCK*n<ticks<hi*CLOCK*n


def rate_pair(a,b):
    x,y=a.get("capture_class",30),b.get("capture_class",30)
    if x!=y or x not in (30,42):return None
    if x==42 and (a.get("epoch")!=99 or b.get("epoch")!=99):return None
    return x


def stamp(f,geom):
    k=speed(geom)
    certify(f["certificate"],k)
    data=measure.identity(f)
    if k==42:data["capture_class"]=42
    return data


def order(frames,geom):
    kind=speed(geom)
    if kind==30:
        stationary.order(frames)
        for f in frames:certify(f["certificate"],kind)
        return
    need(len(frames)==8,"eight_native_frames_required")
    need(len({tuple(f[k] for k in ("calib_id","cfg_epoch","generation","width","height","flags"))
              for f in frames})==1 and frames[0]["cfg_epoch"]==99,"profile_change")
    for frame in frames:certify(frame["certificate"],42)
    for a,b in zip(frames,frames[1:]):
        delta=(b["certificate"]["tick"]-a["certificate"]["tick"])&0xffffffffffffffff
        need(((b["frame_id"]-a["frame_id"])&0xffffffff)==1 and
             interval(delta,1,42),"discontinuity")


def frames8(frames,geom):
    # The archival geometry evaluator has its own immutable 30-Hz receipt.
    from . import inspection as old
    if speed(geom)==30:
        return old.frames8(frames,geom)
    order(frames,geom)
    raw=[]
    for f in frames:
        geom.identity(f)
        c=f["certificate"]
        need(abs(c["skew_lines"])<=1.,"unsynchronized")
        need(c["loc_ok"] and not c["loc_error"],"unverified_locator")
        desc=measure.describe(f)
        need(binocular(desc),"poor_signal")
        raw.append(old.np.frombuffer(f["raw"],old.DTYPE).reshape(480,640))
    motion=old.burst.check([(r["raw_left"].copy(),r["raw_right"].copy()) for r in raw])
    need(motion<=1.,"moved_surface")
    return raw,motion


def disjoint(a,b,g0,g1):
    kind=rate_pair(a,b)
    if kind==30:
        capture_scope.validate(a,b,g0,g1)
        return
    need(kind==42 and g0==g1 and a["cal"]==b["cal"],"different_profile")
    df=(b["id"]-a["id"])&0xffffffff
    dt=(int(b["tick"])-int(a["tick"]))&0xffffffffffffffff
    need(df>=8 and dt>0 and a["crc"]!=b["crc"],"duplicate_view")
    need(interval(dt,df,42) and dt<=184*CLOCK,"discontinuity")
