"""V7 COM9 receiver. Only completed replays count, never heartbeats."""
import argparse
import binascii
import json
import struct
import time
from pathlib import Path

MAGIC=b"\xaa\x55\xd6\x02"
FMT=struct.Struct("<4sBBBBIihHHIHHHHBBIIHHHHHHH")
FIELDS=("magic length flags diag status pair_id dt_cyc dline cam1 cam2 stale "
        "line_l line_r corrections first_addr expected actual frozen_pair capture "
        "issued completed pixels depth_crc left_crc right_crc crc").split()
assert FMT.size == 58


def decode(packet):
    if len(packet)!=58 or not packet.startswith(MAGIC) or packet[4]!=58:
        raise ValueError("header")
    row=dict(zip(FIELDS,FMT.unpack(packet)))
    if binascii.crc_hqx(packet[:-2],0xffff)!=row["crc"]:
        raise ValueError("crc")
    del row["magic"]
    flags,diag,status=row["flags"],row["diag"],row["status"]
    row.update(locked=bool(status&8),vts_failed=bool(status&16),replay_done=bool(status&128),
               first_bus=status&3,retries=diag>>4,init_err_flags=diag&15,
               flip_hw=bool(flags&16),ae_locked=bool(flags&8),dt_ms=row["dt_cyc"]/27000)
    return row


class Audit:
    def __init__(self):
        self.buf=bytearray()
        self.bad=0
        self.fingerprints={}
        self.events=set()
        self.errors=[]
        self.last=None
        self.locked_pairs=[]
        self.last_pair=None
        self.stale=None
        self.unlocked=0

    def feed(self,data):
        self.buf.extend(data)
        while len(self.buf)>=58:
            idx=self.buf.find(MAGIC)
            if idx<0:
                del self.buf[:-3]
                break
            del self.buf[:idx]
            if len(self.buf)<58: break
            try:
                r=decode(self.buf[:58])
            except ValueError:
                self.bad+=1
                del self.buf[0]
                continue
            del self.buf[:58]
            # Heartbeats may repeat a pair ID. Each ID contributes at most
            # once and only a continuous post-lock run can qualify.
            if r["pair_id"]!=self.last_pair:
                if self.last_pair is not None and ((r["pair_id"]-self.last_pair)&0xffffffff)!=1:
                    self.locked_pairs.clear()
                self.last_pair=r["pair_id"]
                if self.stale is not None and self.stale!=r["stale"]:
                    self.locked_pairs.clear()
                self.stale=r["stale"]
                if (r["flags"]&0x7f==0x3b and r["status"]&0x5c==0x0c and
                    not r["init_err_flags"] and min(r["line_l"],r["line_r"])>=16 and
                    abs(r["line_l"]-r["line_r"])<=4 and abs(r["dline"])<=2 and
                    abs(r["dt_cyc"])<=2*min(r["line_l"],r["line_r"])):
                    self.locked_pairs.append(abs(r["dt_cyc"])/r["line_l"])
                else:
                    self.locked_pairs.clear()
                    self.unlocked+=1
            if r["replay_done"]:
                key=(r["capture"],r["frozen_pair"])
                event=key+(r["completed"],)
                signature=tuple(r[k] for k in ("left_crc","right_crc","depth_crc"))
                if (r["flags"]!=0x3b or r["status"]&0x7c!=0x2c or r["init_err_flags"] or
                    r["pixels"]!=19200 or r["issued"]!=r["completed"] or
                    min(r["line_l"],r["line_r"])<16 or abs(r["line_l"]-r["line_r"])>4 or
                    abs(r["dline"])>2 or r["capture"]==0):
                    self.errors.append("invalid_replay")
                if event in self.events: self.errors.append("duplicate")
                if self.last is not None and (self.last+1)&65535!=r["completed"]:
                    self.errors.append("sequence")
                self.last=r["completed"]
                self.events.add(event)
                if self.fingerprints.setdefault(key,signature)!=signature:
                    self.errors.append("crc_drift")
            yield r

    def sync_summary(self):
        seq=sorted(self.locked_pairs)
        return dict(consecutive_pairs=len(seq),unlocked=self.unlocked,
                    max_skew_lines=max(seq,default=None),
                    p95_skew_lines=seq[(95*len(seq)-1)//100] if seq else None)

    def passed(self,n=15,pairs=0):
        return len(self.locked_pairs)>=pairs and len(self.events)>=n and len(self.fingerprints)==1 and not self.bad and not self.errors


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--port",default="COM9")
    parser.add_argument("--seconds",type=float,default=60)
    parser.add_argument("--pairs",type=int,default=300)
    parser.add_argument("--out",type=Path,required=True)
    args=parser.parse_args()
    import dual_ov5640_serial as dos
    audit=Audit()
    with args.out.open("x",encoding="utf8") as log:
        ser=dos.Win32Serial(args.port,921600,timeout_ms=200)
        try:
            end=time.monotonic()+args.seconds
            while time.monotonic()<end and (len(audit.events)<15 or len(audit.locked_pairs)<args.pairs):
                for row in audit.feed(ser.read(4096)):
                    print(json.dumps(row),file=log,flush=True)
        finally:
            ser.close()
        print(json.dumps(dict(completed=len(audit.events),bad=audit.bad,errors=audit.errors,
                              sync=audit.sync_summary(),passed=audit.passed(pairs=args.pairs))),file=log)
    raise SystemExit(0 if audit.passed(pairs=args.pairs) else 1)
