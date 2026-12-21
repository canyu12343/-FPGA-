"""Strict receiver for diagnostic A5 4E packets and the existing OSC9 UART.

Data are frame IDs, topology and checksums. No coordinates, images or metric
claims. Unknown packets and failed CRCs never update the last valid result.
"""
from collections import Counter
import struct
from .camera_status import crc_ok, decode as decode_camera, legacy

def decode(packet):
    if (len(packet)!=24 or packet[:2]!=b"\xa5\x4e" or packet[21]!=0xd1
            or not crc_ok(packet)):
        raise ValueError("invalid region witness")
    fid, = struct.unpack_from("<I", packet, 2)
    fields = int.from_bytes(packet[6:14], "little")
    hits = fields & 15
    count, fg, area = ((fields >> i) & 0xfffff for i in (4,24,44))
    checksum, epoch, flags = struct.unpack_from("<IHB", packet, 14)
    seen, valid, error = bool(flags & 64), bool(flags & 32), bool(flags & 16)
    fault = flags & 15
    lost = bool(flags & 128)
    if not 2<=epoch<=255 or hits not in (0,1,3,7,15) or not 0<=area<=fg<=640*480:
        raise ValueError("malformed region witness")
    if (count > fg or count>640*480//2 or bool(hits)!=bool(area)
        or hits and (area < 16 or count < hits.bit_count())
        or seen and (valid==error or error!=bool(fault))
        or error and (count or hits or checksum)
        or valid and bool(count)!=bool(fg)):
        raise ValueError("impossible topology")
    return dict(kind="regions",pair=fid,epoch=epoch,raw=flags,overrun=lost,
                unique=seen,valid=valid,error=error,flags=fault,
                ok=flags==0x60,fg=fg,components=count,largest=area,hits=hits,crc=checksum)

class Parser:
    def __init__(self):
        self.buf=bytearray()
        self.counters=Counter()
    def push(self,data):
        self.buf.extend(data)
        rows=[]
        while len(self.buf)>=2:
            prefix=self.buf[1]
            if self.buf[0]!=0xa5 or prefix not in (0x39,0x3b,0x4d,0x4e):
                self.counters["discard"]+=1
                del self.buf[0]
                continue
            size=20 if prefix==0x39 else 24
            if len(self.buf)<size:
                break
            raw=bytes(self.buf[:size])
            if size==24 and not crc_ok(raw):
                self.counters["crc_error"]+=1
                del self.buf[0]
                continue
            try:
                if prefix==0x39:
                    row=dict(legacy(raw),kind="status")
                elif prefix==0x4d:
                    row=decode_camera(raw)
                elif prefix==0x4e:
                    row=decode(raw)
                else:
                    self.counters["echo"]+=1
                    del self.buf[:size]
                    continue
            except ValueError:
                self.counters["malformed"]+=1
                del self.buf[0]
                continue
            self.counters[row["kind"]]+=1
            del self.buf[:size]
            rows.append(row)
        return rows
