"""Time and source contract for two disjoint operator requests."""
from udp_contest_v9 import CLOCK
from .panels import need


def validate(earlier,current,g0,g1):
    need(g0==g1 and all(earlier[k]==current[k] for k in ("epoch","cal")),"different_profile")
    df=(int(current["id"])-int(earlier["id"]))&0xffffffff
    dt=(int(current["tick"])-int(earlier["tick"]))&0xffffffffffffffff
    # Endpoints belong to different eight-frame bursts. Transfer loss
    # between bursts is allowed. Replayed frames, resets and mixed sockets
    # are not. The real camera stays near 30 Hz; accommodate blanking changes.
    need(df>=8 and dt>0 and earlier["crc"]!=current["crc"],"duplicate_view")
    need(0<df<1<<31 and .025*CLOCK*df<dt and dt<=184*CLOCK,"discontinuity")
