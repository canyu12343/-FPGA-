"""Local, non-imaging COM9 diagnostics for the standalone dual-eye bitstream."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import struct
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent/"hdmi_probe_v11"))
from probe_rx import checksum

SYNC = b"\xa5\x75"
PACKET = struct.Struct(">2s6B4H3B")


class Decoder:
    def __init__(self):
        self.buf = bytearray()
        self.rows = []
        self.bad = self.invalid = self.missing = 0

    def push(self, data):
        self.buf.extend(data)
        while len(self.buf)>=PACKET.size:
            off=self.buf.find(SYNC)
            if off<0:
                del self.buf[:-1]
                return
            del self.buf[:off]
            if len(self.buf)<PACKET.size:
                return
            msg=self.buf[:PACKET.size]
            if checksum(msg[:-1])!=msg[-1]:
                self.bad+=1
                del self.buf[:1]
                continue
            del self.buf[:PACKET.size]
            _,ver,flags,step,fault,echo,status,reads,raster,left,right,bad,seq,_=PACKET.unpack(msg)
            if ver!=1 or step>51 or fault>4 or (step>1 and echo!=0x5a and fault==0) or bad>63:
                self.invalid+=1
                continue
            if self.rows and seq!=(self.rows[-1]["seq"]+1)&255:
                self.missing+=1
            self.rows.append(dict(seq=seq,mode=flags&3,cam_flags=flags>>2,step=step,
                 fault=fault,echo=echo,status_0502=status,reads=reads,raster=raster,
                 left=left,right=right,errors=bad))

    def summary(self,expected_fps=30):
        if expected_fps not in (30,42):
            raise ValueError("unknown camera rate")
        lo,hi=(6,9) if expected_fps==30 else (9,12)
        rows=self.rows
        out=dict(packets=len(rows),crc=self.bad,invalid=self.invalid,gaps=self.missing,
                 panel_verified=False,internal_ok=False,expected_fps=expected_fps)
        if not rows:
            return out
        last=rows[-1]
        out["last"]=last
        begin=len(rows)-1
        while begin>0 and rows[begin-1]["mode"]==last["mode"] and rows[begin-1]["cam_flags"]==63:
            begin-=1
        tail=rows[begin:]
        out["steady_packets"]=len(tail)
        if len(tail)<2:
            return out
        intervals={k:[(y[k]-x[k])&65535 for x,y in zip(tail,tail[1:])]
                   for k in ("raster","left","right","reads")}
        out["hz_from_board"]={k:round(4*sum(v)/len(v),3) for k,v in intervals.items()}
        out["quarter_second_min_max"]={k:[min(v),max(v)] for k,v in intervals.items()}
        out["status_0502_raw"]=sorted(set(r["status_0502"] for r in tail))
        out["internal_ok"]=bool(len(tail)>=9 and not(self.bad or self.invalid or self.missing)
            and all(r["cam_flags"]==63 and r["step"]==51 and r["echo"]==90
                    and r["fault"]==r["errors"]==0 for r in tail)
            and all(n==15 for n in intervals["raster"])
            and all(lo<=n<=hi for eye in ("left","right") for n in intervals[eye])
            and all(abs(out["hz_from_board"][eye]-expected_fps)<.6 for eye in ("left","right"))
            and sum(intervals["reads"])>0)
        return out


def command(mode):
    if mode not in range(4):
        raise ValueError("display mode")
    code=0x70+mode
    return bytes((0xa5,0x5a,code,code^0xff))


def run(seconds,mode,expected_fps=30):
    sys.path.insert(0, str(ROOT/"verification/v11_verify"))
    from hdmi_uart_win import open_port
    if not 3<=seconds<=1800:
        raise ValueError("duration")
    rx=Decoder()
    changed=False
    with open_port(115200) as link:
        start=time.monotonic()
        while time.monotonic()-start<seconds:
            rx.push(link.read(96))
            if mode is not None and not changed and len(rx.rows)>=3:
                if rx.bad or rx.missing or rx.invalid or any(r["step"]!=51 or
                        r["echo"]!=90 or r["fault"] for r in rx.rows[-3:]):
                    raise RuntimeError("display identity not confirmed")
                payload=command(mode)
                if link.write(payload)!=len(payload):
                    raise OSError("incomplete mode request")
                changed=True
    report=rx.summary(expected_fps)
    report.update(mode_requested=mode,mode_confirmed=mode is None or (
        changed and len(rx.rows)>=6 and all(r["mode"]==mode for r in rx.rows[-3:])))
    name="eyes_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path=ROOT/"board_test_kit/results_v11"/name
    path.mkdir(parents=True,exist_ok=False)
    (path/"counter.json").write_text(json.dumps(rx.rows),encoding="ascii")
    (path/"summary.json").write_text(json.dumps(report,indent=2),encoding="ascii")
    print(name, json.dumps(report))
    return report["internal_ok"] and report["mode_confirmed"]


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--seconds",type=int,default=8)
    cli.add_argument("--mode",type=int,choices=range(4),default=None,
                     help="Optional volatile data phase (bit 0), RGB444 (bit 1)")
    cli.add_argument("--expected-fps",type=int,choices=(30,42),default=30)
    args=cli.parse_args()
    raise SystemExit(0 if run(args.seconds,args.mode,args.expected_fps) else 1)
