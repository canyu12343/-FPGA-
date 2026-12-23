"""Opt-in empty-ground evidence for a single continuous camera session."""
from dataclasses import dataclass
from udp_contest_v9 import CLOCK
from ..panels import need
from .. import measure
from . import cadence


@dataclass(frozen=True)
class Reference:
    background: object
    last: dict
    generation: int
    seconds: float

    @classmethod
    def record(cls,background,frame,generation,geom=None):
        tag=measure.identity(frame) if geom is None else cadence.stamp(frame,geom)
        return cls(background,tag,generation,float(frame["seconds"]))

    def checked(self,frame,gen,cam):
        """Require two nonoverlapping bursts on the same bound receiver.

        The enclosing Timed value is an upper wall-clock limit. Also
        check both clocks and the actual hardware sequence. A restarted
        camera or a discontinuity invalidates the old observation.
        """
        prev,now=self.last,measure.identity(frame)
        need(self.generation==gen and self.background.cam==cam and
             all(prev[k]==now[k] for k in ("epoch","cal","generation")),"reference_profile_changed")
        df=(int(now["id"])-int(prev["id"]))&0xffffffff
        dt=((int(now["tick"])-int(prev["tick"]))&0xffffffffffffffff)/CLOCK
        elapsed=float(frame["seconds"])-self.seconds
        need(8<=df<1<<31 and prev["crc"]!=now["crc"],"reference_overlap")
        kind=prev.get("capture_class",30)
        cadence.certify(frame["certificate"],kind)
        need(cadence.interval(dt*CLOCK,df,kind) and 0.<dt<=600. and
             0.<elapsed<=600. and abs(dt-elapsed)<.50,"reference_time_changed")
        return self.background


def reason(name):
    return dict(accepted=False,registered=False,point=None,reason=name)


def attach(report,packet):
    """The server exports only the Q6 and coordinates of the actual last image."""
    if report.get("point") is not None:
        p=report["point"]
        x,y=p["uv"]
        code=int(packet["disp_q"][y,x])
        bits=int(packet["conf"][y,x])
        need(p["frame_index"]==7 and code==p["q6"] and
             0<code<96*64 and bits&210==194,"reference_endpoint_changed")
    return dict(report,terminal_crc=int(packet["crc32"]))
