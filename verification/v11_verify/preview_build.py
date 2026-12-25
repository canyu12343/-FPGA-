"""Run the actual routed-source video path with two asynchronous RGB565 cameras and five clocks."""
from preview_stage import check as staged,need,run_dir,stage,get,cp,Path,re,signature
from dev_pixels import WORK
import sys

HERE=Path(__file__).resolve().parent
fixed=stage.fixed
HARN="tb_dvp_v11.v"
DRIVER="dvp_clock.cpp"


def home(key):
    need(re.fullmatch(r"dvp_\d{8}_\d{6}_\d{3}",key),"invalid DVP check")
    d=WORK/key
    need(d.resolve()==d,"redirected path")
    return d


def wrapper(board):
    source=board.decode("utf-8")
    pieces=[]
    for start,end in (("    wire prst,trst;","    reg [19:0] cam_por;"),
                      ("    wire flip_hw_ok,","    ov5640_dual_init_sync #"),
                      ("    wire c1_vs_tog,","    reg [22:0] por;"),
                      ("    reg [1:0] pair_pipe;","    GTP_ODDR_E1 ethclock")):
        need(source.count(start)==source.count(end)==1,"changed instance boundary")
        part=source[source.index(start):source.index(end)]
        need(len(part)>120,"empty fragment")
        pieces.append(part.rstrip())
    block="\n".join(pieces)
    # Supply pre-initialized sensor and link pins at the boundaries.
    # Preserve the SCCB state qualifiers on the actual pair gate.
    for wire in ("vts_ready","vts_done","vts_failed"):
        need(block.count(","+wire+",")>=1,"VTS interface")
        block=block.replace(","+wire+",",",",1)
    for wire in ("exp_q4","gain_q4","flip_hw_ok"):
        need(wire+"," in block,"exposure interface")
        block=block.replace(wire+",","",1)
    base=(HERE/HARN).read_text("utf-8")
    need(block.count("contest_path_v9 engine(")==1 and block.count("pair_timestamp_v6 #")==1 and
         block.count("vts_servo_fine_v9 #")==1 and base.count("// INSERT_BOARD_FRAGMENTS")==1,"missing real logic")
    return base.replace("    // INSERT_BOARD_FRAGMENTS",block).encode()


def design(run):
    cfg=staged(run)
    board=run_dir(run)
    src=board/"src"
    need(cfg["epoch"]==96 and cfg["cell"],"preview board required")
    files={}
    for name,h in cfg["files"].items():
        if name.endswith((".v",".vh",".hex")) and name!="contest_board_v9.v":
            raw=(src/name).read_bytes()
            need(signature(raw)==h,"source changed "+name)
            files[name]=raw
    top=(src/"contest_board_v9.v").read_bytes()
    need(signature(top)==cfg["files"]["contest_board_v9.v"],"top")
    files[HARN]=wrapper(top)
    files[DRIVER]=(HERE/DRIVER).read_bytes()
    return files,dict(run=run,epoch=96,top=signature(top),shared=len(files)-2,
        from_board=fixed(board/"preview.json"),driver=fixed(HERE/HARN),
        recipe=fixed(HERE/"build_preview.ps1"),builder=fixed(Path(__file__)),
        files={k:signature(v) for k,v in files.items()})


def check(key):
    d=home(key)
    cfg=get(d/"manifest.json")
    _,expected=design(cfg["run"])
    need(expected==cfg and {p.name:fixed(p) for p in (d/"src").iterdir()}==cfg["files"],"source drift")
    exe=d/"obj/check.exe"
    need(fixed(exe)==(d/"signed.txt").read_text().strip().lower(),"compiled binary")
    return d,exe,cfg


if __name__=="__main__":
    _,cmd,key,*extra=sys.argv
    if cmd=="stage":
        d=home(key)
        f,m=design(*extra)
        (d/"src").mkdir(parents=True,exist_ok=False)
        for k,b in f.items():
            with (d/"src"/k).open("xb") as fd:fd.write(b)
        cp.save(d/"manifest.json",m)
    elif cmd=="verify":print(check(key)[0].name,"COMPILED")
    else:raise ValueError(cmd)
