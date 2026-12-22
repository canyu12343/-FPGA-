"""Assemble an isolated E98 trial on the same optical calibration as E97."""
from portable_e97 import (ROOT,HERE,FOLDER,PROJECTS,MAC,HEADER,MANIFEST,table,files,resolve,
    boot,unicast,elaborate,address,lf,sha,dump,read,check,datetime,Path,re,argparse)
from geometry_v11 import support_profile as support

AXIS="axial_support_v11.v"
ENGINE="contest_path_v9.v"


def engine(raw):
    def change(s,t):
        nonlocal raw
        a=s.encode("ascii")
        check(raw.count(a)==1,"expected E97 hardware boundary")
        raw=raw.replace(a,t.encode("ascii"))
    change("wire complete,failed,sending;","""wire complete,failed,sending;
    wire axis_send,axis_first,axis_last,axis_fault;
    wire [55:0] axis_data;""")
    change("wire core_error=raw_failed","wire core_error=axis_fault || raw_failed")
    change("    contest_queue_v10 #(","""    axial_support_v11 #(.W(W),.H(H)) support(
        clk,rst,launch,commit,cancel,v,first,last,{confidence,q,r,l,raw_pair},
        axis_send,axis_first,axis_last,axis_data,axis_fault);
    contest_queue_v10 #(""")
    change("tid,tphase,v,first,last,{confidence,q,r,l,raw_pair},certificate,",
           "tid,tphase,axis_send,axis_first,axis_last,axis_data,certificate,")
    return raw


def render(d,ipv4,mac):
    spec,diff=table()
    src=files(spec,diff)
    check(AXIS not in src,"assembly conflict")
    src[MAC]=unicast(src[MAC],ipv4,mac)
    src[ENGINE]=engine(src[ENGINE])
    src[AXIS]=lf(read(FOLDER.parent/AXIS))
    _,hist,grid,required=resolve(spec)
    p=hist[0]
    sources={k:sha(lf(src[k])) for k in (ENGINE,AXIS)}
    sources["portable_e98.py"]=sha(lf(read(Path(__file__).resolve())))
    digest,code=support.key(p,sources)
    profile=dict(p,epoch=98,wire_id=code,internal_id=code,support_sources=sources,
        support_mode=support.VERSION,support_sha256=digest,
        camera=dict(p["camera"],cfg_epoch=98,calib_id=code))
    hist.insert(0,profile)
    geom=support.FrameGeometry(*hist)
    # The ROM packet format uses profile.epoch. The E97 include has a
    # separate literal for its epoch. Change that literal on this path only.
    bundle=boot(grid,required,profile,d/"src")
    epoch=b"V9_CFG_EPOCH=16'd97;"
    check(bundle[HEADER].count(epoch)==1,"config header drift")
    bundle[HEADER]=bundle[HEADER].replace(epoch,b"V9_CFG_EPOCH=16'd98;")
    src.update(bundle)
    check(len(src)==62 and sum(k.endswith(".v") for k in src)==57,"source inventory")
    manifest=dict(run=d.name,mode="same_camera_axial",version=MANIFEST,private=True,epoch=98,
        profile=hist,metric=True,measurement_verified=False,verified_on_board=False,
        files={k:sha(b) for k,b in src.items()})
    return src,manifest,geom,grid


def project(name):
    check(re.fullmatch(r"axial_\d{8}_\d{6}_\d{6}_s[123]",name),"build name")
    d=PROJECTS/name
    check(d.resolve()==d,"project path")
    return d


def verify(name,ipv4,mac):
    d=project(name)
    src,expected,geom,grid=render(d,ipv4,mac)
    check(read(d/"assembly.json")==dump(expected),"assembly receipt")
    check({p.name:sha(read(p)) for p in (d/"src").iterdir()}==expected["files"],"staged source difference")
    return expected,geom,grid


def stage(ipv4,mac,seed,tool=None):
    name="axial_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=project(name)
    src,bind,_,_=render(d,ipv4,mac)
    (d/"src").mkdir(parents=True,exist_ok=False)
    for k,v in src.items():
        with (d/"src"/k).open("xb") as f:f.write(v)
    with (d/"assembly.json").open("xb") as f:f.write(dump(bind))
    elaborate(d,tool)
    verify(name,ipv4,mac)
    return name


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cmd=cli.add_mutually_exclusive_group(required=True)
    cmd.add_argument("--stage",type=int,choices=(1,2,3))
    cmd.add_argument("--verify")
    a=cli.parse_args()
    if a.stage:print(stage(*address(),a.stage))
    else:
        verify(a.verify,*address())
        print("VERIFIED",a.verify)
