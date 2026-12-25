"""Local diagnostic protocol for a qualified guard build.

Without --write-com9 the CLI does not open any device. A read request still
requires a serial transmission. A retry repeats the board reference script
for address B2 only. No flash, network configuration or camera writes.
"""
import argparse
import binascii
import json
import secrets
import struct
import time

def crc(data):
    return struct.pack("<H",binascii.crc_hqx(data,0xffff))

def mode(phase,rgb,quiet):
    if phase not in (0,1) or rgb not in (888,444,222) or quiet not in (0,1):
        raise ValueError("invalid display profile")
    return 0x20 | (phase<<3) | ((888,444,222).index(rgb)<<1) | int(quiet)

def encode(op,nonce):
    if not (op in (0,0x40) or op in range(0x20,0x26) or op in range(0x28,0x2e)):
        raise ValueError("invalid diagnostic command")
    raw=struct.pack("<8sBBH2s",b"\xa5\x5ePG200G",op,op^255,nonce,b"\x8b\x3c")
    return raw+crc(raw)

def decode(blob,op,nonce):
    if (len(blob)!=24 or blob[:5]!=struct.pack("<2sBH",b"\xa5\x5f",op,nonce)
            or crc(blob[:-2])!=blob[-2:]):
        raise ValueError("wrong CRC, length, type or ticket")
    req,actual,n,state,script,raw,echo,polls,skipped,published,bad,lit,scans=(
        struct.unpack("<7BHBHBHH",blob[5:-2]))
    if req>>4!=1 or (req&6)==6 or (actual&6)==6:
        raise ValueError("unexpected guard revision")
    return dict(op=op,nonce=nonce,desired=req&15,applied=actual&15,
                rgb=(888,444,222)[(actual>>1)&3],quiet=bool(actual&1),
                phase=(actual>>3)&1,last_scan_phase=actual>>7,
                controls=n,busy=bool(actual&16),left=bool(actual&64),right=bool(actual&32),
                i2c_error=state>>5,configured=bool(state&16),failed=bool(state&8),
                live=bool(state&4),scan_recent=bool(state&2),g25_high=bool(state&1),
                step=script>>2,retries=script&3,reg0502=raw,echo=echo,polls16=polls,
                skipped8=skipped,published16=published,scan_errors_sat8=bad,
                both_lit16=lit,scans16=scans,sink_verified=False)

def exchange(port,op):
    ticket=secrets.randbelow(65536)
    frame=encode(op,ticket)
    if port.write(frame)!=len(frame):
        raise RuntimeError("incomplete diagnostic request")
    end=time.monotonic()+2
    buffer=bytearray()
    while time.monotonic()<end:
        buffer.extend(port.read(96))
        while len(buffer)>=24:
            if buffer[:2]==b"\xa5\x5f":
                try:return decode(bytes(buffer[:24]),op,ticket)
                except ValueError:pass
            del buffer[0]
    raise RuntimeError("no valid reply, no automatic write retry")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("wired")
    p.add_argument("action",choices=("status","set","retry"))
    p.add_argument("--phase",type=int,choices=(0,1))
    p.add_argument("--rgb",type=int,choices=(888,444,222))
    p.add_argument("--rgmii",choices=("send","quiet"))
    p.add_argument("--write-com9",action="store_true")
    args=p.parse_args()
    parts=(args.phase,args.rgb,args.rgmii)
    if args.action=="set":
        if None in parts:p.error("set requires phase, rgb and rgmii")
        code=mode(args.phase,args.rgb,args.rgmii=="quiet")
    else:
        if any(x is not None for x in parts):p.error("only set accepts modes")
        code=0 if args.action=="status" else 0x40
    if not args.write_com9:
        print("Dry run, no serial port opened. Command",hex(code))
        return
    from live_binding import decode as binding
    from hdmi_uart_win import open_port
    receipt,_,_=binding(args.wired)
    if not receipt["run"].startswith(("guard30_","guard42_")):
        raise ValueError("requires a verified guard firmware receipt")
    with open_port(921600) as port:
        before=exchange(port,0)
        print(json.dumps(before,sort_keys=True))
        if args.action=="status":return
        if args.action=="retry" and before["busy"]:raise RuntimeError("controller busy")
        ack=exchange(port,code)
        print(json.dumps(ack,sort_keys=True))
        if ack["controls"]!=(before["controls"]+1)%256:
            raise RuntimeError("request was declined, leave current mode intact")
        end=time.monotonic()+3.
        while time.monotonic()<end:
            time.sleep(.2)
            after=exchange(port,0)
            if code==0x40:
                complete=not after["busy"] and after["configured"] and after["polls16"]>0
            else:
                complete=(after["desired"]==after["applied"]==(code&15) and
                          after["last_scan_phase"]==args.phase and after["scan_recent"])
            if complete:
                print(json.dumps(after,sort_keys=True))
                return
        raise RuntimeError("controller has not applied the request, check status separately")

if __name__=="__main__":main()
