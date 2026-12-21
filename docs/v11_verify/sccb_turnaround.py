"""Apply a quarter-divider wait before placing a STOP or repeated START.

The versioned board source is immutable. Change only ST_NEXT in the
staged copy. The normal write/read data bit path is unchanged.
"""
import hashlib

ORIGINAL="aba41e6f7154519ca6de8596b137aad5dc97102f7d81b23227139eecbb709b05"


def turnaround(raw):
    if hashlib.sha256(raw).hexdigest()!=ORIGINAL:raise ValueError("unexpected SCCB input")
    old=b"if (st == ST_NEXT) begin"
    if raw.count(old)!=1:raise ValueError("SCCB decision block")
    new=b"""// Give the falling SCL edge time to reach the remote camera before
                // changing SDA. At 27 MHz and QDIV=54 this is 2 us rather
                // than 37 ns. Do not change normal byte-to-byte timing.
                if (st == ST_NEXT && (nx_kind == K_STOP || nx_kind == K_RSTART) && !tick) begin
                    qt <= qt + 16'd1;
                end else if (st == ST_NEXT) begin"""
    if b"\r\n" in raw:new=new.replace(b"\n",b"\r\n")
    return raw.replace(old,new)
