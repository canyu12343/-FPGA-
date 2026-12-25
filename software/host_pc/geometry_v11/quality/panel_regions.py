"""Numerical E99 auditing for simultaneous panel and Ethernet tests.

One pass for the four-neighbour labels, positions and D1 topology. This code
never generates a camera image, uses the captured proposal to choose its own
answer or alters a UDP certificate. The portable oracle stays independent.
"""
from pathlib import Path
import ctypes as ct
import os
import subprocess
import tempfile
import time
import zlib
from geometry_v10 import metric_input_v10 as mi
from udp_contest_v9 import CLOCK, DTYPE
from .cloud_profile import validate

SOURCE=Path(__file__).with_suffix(".cpp")
DIR=SOURCE.parents[4]/".sim_out/v11/rx"
DLL=DIR/("panel_regions_"+mi.digest(SOURCE)[:20]+".dll")
STAMP=DLL.with_suffix(".sha256")
COUNT=24+9*4
Vector=ct.c_int64*COUNT
LENGTH=640*480*7
if (DTYPE.itemsize!=7 or DTYPE.names!=("raw_left","raw_right","left","right","disp_q","conf")
        or tuple(DTYPE.fields[k][1] for k in DTYPE.names)!=(0,1,2,3,4,6)):
    raise ValueError("unexpected OSC9 pixel layout")


def version():
    if not (DLL.resolve(strict=True)==DLL and STAMP.resolve(strict=True)==STAMP
            and STAMP.read_text("ascii").strip()==mi.digest(DLL)):
        raise ValueError("rebuild the panel region verifier")
    return dict(python=mi.digest(Path(__file__)),cpp=mi.digest(SOURCE),dll=mi.digest(DLL))


def build():
    if os.name!="nt" or ct.sizeof(ct.c_void_p)!=8:
        raise RuntimeError("use the 64-bit Windows toolchain on the board workstation")
    DIR.mkdir(exist_ok=True,parents=True)
    if not DLL.exists():
        with tempfile.TemporaryDirectory(dir=DIR) as tmp:
            out=Path(tmp)/DLL.name
            subprocess.run([mi.COMPILER,"-std=c++17","-O3","-static","-shared","-Wall","-Wextra",
                            "-Werror","-Wl,--no-insert-timestamp",SOURCE,"-o",out],check=True,timeout=120)
            digest=mi.digest(out)
            out.rename(DLL)
            with STAMP.open("x",encoding="ascii") as f:f.write(digest+"\n")
    return version()


def library():
    version()
    module=ct.CDLL(str(DLL))
    fn=module.panel_regions
    fn.argtypes=[ct.c_char_p,ct.c_size_t,ct.c_int,ct.POINTER(ct.c_int64),ct.c_size_t]
    fn.restype=ct.c_int
    return fn


def regions(fn,blob,p):
    if type(blob) is not bytes or len(blob)!=LENGTH:
        raise ValueError("one complete VGA frame required")
    fb=int(p["FB_MM_Q4"])
    if not 0<fb<=100000000:raise ValueError("invalid scale")
    data=Vector()
    status=fn(blob,len(blob),fb,data,COUNT)
    if status:
        text={-1:"layout",-2:"workspace",-3:"reserved disparity",-4:"axis flag mismatch"}
        raise ValueError("E99 verification "+text.get(status,str(status)))
    n,fg,accepted,rows,axes,level=data[:6]
    alert=(level,data[6:11])
    ml,mr,cl,cr,flat=data[11:16]
    area=384*512
    high=max(ml,mr)
    bright=high>=164*area or max(cl,cr)>=area//8 or (bool(flat) and min(ml,mr)>=90*area)
    dark=high<60*area and max(cl,cr)<area//32
    probe=dict(axes=axes,mean_l=ml>>10,mean_r=mr>>10,clip_l=cl>>10,clip_r=cr>>10,
               flat=bool(flat),bright=bright,mode94=bright,dark=dark)
    pos=None
    crc_word=0
    hits=min(accepted,4)
    for k in range(hits):
        values=data[24+9*k:33+9*k]
        record=0
        for value,bits in zip(values,(12,12,12,12,12,20,32,32,36),strict=True):
            if not 0<=value<1<<bits:raise ValueError("D1 topology overflow")
            record=(record<<bits)|value
        crc_word|=record<<(180*k)
        if k==0:
            _,x0,y0,x1,y1,size,sx,sy,sd=values
            z=fb*size//sd
            def metric(total,center,focal):
                delta=total//size-int(p[center])
                value=abs(delta)*z//int(p[focal])
                return -value if delta<0 else value
            pos=dict(x0=x0,y0=y0,x1=x1,y1=y1,z_mm=z,
                     x_mm=metric(sx,"CX_INT","FX_INT"),y_mm=metric(sy,"CY_INT","FY_INT"))
    ref=dict(components=n,fg=fg,admissible=accepted,support_rows=rows,largest=data[29],
             crc=zlib.crc32(crc_word.to_bytes(90,"little")),hits=(1<<hits)-1)
    return ref,pos,alert,probe


def inspect(fn,geom,frame):
    """Check an already validated physical frame against the original host contracts."""
    start=time.perf_counter()
    if geom.wire.epoch!=99:raise ValueError("only bound E99 may enter this path")
    geom.identity(frame)
    c=frame["certificate"]
    ref,pos,alert,probe=regions(fn,frame["raw"],geom.p)
    failures=[]
    fields=("x0","y0","x1","y1","x_mm","y_mm","z_mm")
    if (not c["loc_ok"] or c["loc_error"] or c["found"]!=(pos is not None)
            or any(c[k]!=(pos[k] if pos else 0) for k in fields)):
        failures.append("FPGA_coordinates")
    if alert!=(c["global_alert"],c["sectors"]):failures.append("sector")
    if not 0<c["alert_ticks"]<=CLOCK//20:failures.append("alert_late")
    # Cross-check all XYZ8 samples using the original independent numpy oracle.
    count=validate(frame["xyz8"],frame["disp_q"],frame["conf"],geom.wire.constants)
    probe.update(frame=frame["frame_id"],fg=ref["fg"],loc_error=c["loc_error"],
                 points=count,point_crc=zlib.crc32(frame["xyz8"]))
    if count!=frame["xyz_count"] or probe["point_crc"]!=frame["xyz_crc"]:failures.append("xyz8")
    center=geom.sample(frame,320,240)
    if c["max_q"]:
        entry=geom.sample(frame,c["max_x"],c["max_y"])
        if "z_mm" not in entry or abs(entry["z_mm"]-geom.p["FB_MM_Q4"]/c["max_q"])>.01:
            failures.append("nearest_depth")
    return dict(pair=frame["frame_id"],tick=c["tick"],crc32=frame["crc32"],probe=probe,ref=ref,
                proposal=pos,center=center,alert=alert,errors=failures,ms=1000*(time.perf_counter()-start))
