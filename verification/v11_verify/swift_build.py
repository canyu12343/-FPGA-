"""42-Hz VGA experiment for this 24-MHz dual-camera module.

Geometry and OSC9 epoch still mean the same thing. The rate contract is
bound separately by the unique assembly, rate evidence and the board clock.
No base files are overwritten. This module cannot program a device.
"""
import argparse, json, re
from pathlib import Path
import screen_build as parent
from screen_build import (MAC,HEADER,HERE,PROJECTS,lf,read,dump,sha,address,datetime,check,
                          TOP,AUX,PINS,elaborate)
from fractions import Fraction
SENSOR="ov5640_init_rom_v4.v"
PACER="contest_queue_v10.v"
PCLK=78_400_000
PERIOD=3792*492
RATE=Fraction(PCLK,PERIOD)
INTERVAL=27_000_000/RATE
LINE=INTERVAL/492
TICKS=1744
ARM=4


def project(name):
    check(re.fullmatch(r"swift_\d{8}_\d{6}_\d{6}_s[123]",name),"swift run")
    d=PROJECTS/name
    check(d==d.resolve(),"redirected build")
    return d


def transform(a):
    def sub(file,old,new,count=1):
        check(a[file].count(old)==count,"base drift "+file)
        a[file]=a[file].replace(old,new)
    # 24 MHz external input, predivider 3, VCO 784 MHz and 78.4 MHz DVP.
    # Keep crop, binning, HREF geometry, HTS, VTS and all grid entries.
    changes={
        "303646":"303662",
        "3A0217":"3A0203","3A0310":"3A03D4",
        "3A0927":"3A099E","3A0A00":"3A0A01","3A0BF6":"3A0B59",
        "3A0E03":"3A0E02","3A0D04":"3A0D02",
        "3A1417":"3A1403","3A1510":"3A15D4"}
    for before,after in changes.items():
        sub(SENSOR,("24'h"+before+";").encode(),("24'h"+after+";").encode())
    regs={int(k,16):int(v,16) for k,v in re.findall(rb"24'h([0-9a-fA-F]{4})([0-9a-fA-F]{2});",a[SENSOR])}
    def word(k):return (regs[k]<<8)|regs[k+1]
    check(regs[0x3037]==0x13 and 24_000_000*regs[0x3036]//3==PCLK*10<=800_000_000
          and regs[0x3035]==0x11 and regs[0x3108]==1 and regs[0x3824]==2,"clock map")
    check((word(0x3808),word(0x380a),word(0x380c),word(0x380e))==(640,480,1896,984)
          and word(0x3a02)==word(0x3a14)==980,"sensor geometry or exposure")
    for freq,k,limit in [(100,0x3a08,0x3a0e),(120,0x3a0a,0x3a0d)]:
        check(word(k)==round(PCLK/1896/freq) and regs[limit]==980//word(k),"banding")
    sub(PACER,b"integer PERIOD=2464",f"integer PERIOD={TICKS}".encode())
    sub(PACER,b"integer HIGH=6",f"integer HIGH={ARM}".encode())
    sub(TOP,b".LINE_CYCLES(1800), .MAX_SKEW_CYC(450000)",
            b".LINE_CYCLES(1306), .MAX_SKEW_CYC(321256)")
    # Only the two camera clock declarations may change.
    sub(PINS,b"-period {17.857}",b"-period {12.755}",2)
    check(1506<TICKS<125_000_000/RATE/1600 and RATE>42,"MAC cadence")
    return dict(dvp_hz=PCLK,pixels_per_pair=307200,raster=[1280,720,60],
                hts=1896,vts=984,clock_per_pair=PERIOD,slot_ticks=TICKS,
                drain=ARM,wire_period_min=1506,geometry_epoch=99)


def render(d,ipv4,mac,base):
    a,rec,geom,grid=parent.render(d,ipv4,mac,base)
    rate=transform(a)
    hashes={k:sha(b) for k,b in a.items()}
    check({k for k in hashes if hashes[k]!=rec["files"][k]}=={SENSOR,PACER,TOP,PINS},
          "unexpected swift delta")
    rec=dict(rec,mode="vga42_screen",files=hashes,rate=rate,bridge_assembler=rec["assembler"],
             assembler=sha(lf(read(Path(__file__)))))
    return a,rec,geom,grid


def verify(name,ipv4,mac):
    import json
    d=project(name)
    raw=read(d/"assembly.json")
    _,r,geom,grid=render(d,ipv4,mac,json.loads(raw)["base"])
    check(raw==dump(r) and {p.name:sha(read(p)) for p in (d/"src").iterdir()}==r["files"],"assembly changed")
    return r,geom,grid


def stage(base,seed):
    ip,mac=address()
    name="swift_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=project(name)
    a,r,_,_=render(d,ip,mac,base)
    (d/"src").mkdir(exist_ok=False,parents=True)
    print(name,flush=True)
    for k,b in a.items():
        with (d/"src"/k).open("xb") as f:f.write(b)
    (d/"assembly.json").write_bytes(dump(r))
    elaborate(d)
    verify(name,ip,mac)
    print("READY",name,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--stage",type=int,choices=[1,2,3])
    args=p.parse_args()
    if args.stage:stage(args.run,args.stage)
    else:
        verify(args.run,*address())
        print("VERIFIED",args.run)
