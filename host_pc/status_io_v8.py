"""Read V8 live acquisition status. V7 replay packets have a different format."""
import argparse
import json
import struct
import sys
import time
from pathlib import Path

SYNC=b"\xa5\x38"
PACK=struct.Struct("<2sBBIihHI")
NAMES="left right sync preview hdmi_ack hdmi_error phy_id gigabit".split()


def parse(buf):
    while len(buf)>=PACK.size:
        pos=buf.find(SYNC)
        if pos<0:
            del buf[:-1]
            return
        del buf[:pos]
        if len(buf)<PACK.size:
            return
        _,flags,err,seq,dt,lines,stale,loss=PACK.unpack_from(buf)
        if err>15 or abs(dt)>450000:
            del buf[0]
            continue
        del buf[:PACK.size]
        yield dict(pair=seq,dt_cyc=dt,dline=lines,init_errors=err,stale=stale,
                   capture_loss=loss,**{k:bool(flags&(1<<i)) for i,k in enumerate(NAMES)})


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--port",default="COM9")
    parser.add_argument("--seconds",type=float,default=30)
    parser.add_argument("--out",type=Path,required=True)
    a=parser.parse_args()
    import numpy
    import site
    sys.path.append(site.getusersitepackages())
    from dual_ov5640_serial import Win32Serial
    buf=bytearray()
    last=None
    gaps=0
    packets=0
    unstable=0
    with a.out.open("x",encoding="utf8") as log:
        ser=Win32Serial(a.port,921600,timeout_ms=150)
        try:
            end=time.monotonic()+a.seconds
            while time.monotonic()<end:
                buf.extend(ser.read(1024))
                for r in parse(buf):
                    if last and (r["pair"]-last["pair"])%2**32!=1:
                        gaps+=1
                    if (r["init_errors"] or abs(r["dline"])>2 or not r["sync"] or not r["preview"]
                        or not r["left"] or not r["right"] or r["hdmi_error"] or not r["hdmi_ack"]
                        or (last and any(r[k]!=last[k] for k in ("capture_loss","stale")))):
                        unstable+=1
                    last=r
                    packets+=1
                    print(json.dumps(r),file=log)
        finally:
            ser.close()
    ok=bool(last and not gaps and not unstable and packets>=a.seconds*29)
    print(json.dumps(dict(packets=packets,gaps=gaps,unstable=unstable,last=last,accepted=ok)))
    return int(not ok)


if __name__=="__main__":
    raise SystemExit(main())

