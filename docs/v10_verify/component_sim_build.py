"""VGA line and boot test with exact on-chip statistics exposed through test ports."""
from chart_build_v10 import chart_port,edit,ROOT,HERE,sha,read,write,encode,need,digest,sys,json,re,Path
from desk_core_build import RTL,wrapper
from camera_board import path

def locate(n):
    need(re.fullmatch(r"compengine_\d{8}_\d{6}_\d{3}",n),"row design")
    d=ROOT/".sim_out/v10"/n
    need(d.resolve()==d,"redirect")
    return d

def source(parent):
    root=path(parent)
    cfg=json.loads((root/"component.json").read_bytes())
    src=root/"src"
    m=cfg["grid"]
    need(cfg["name"]==parent and cfg["profile"]=="component_diagnostic" and m["wire_id"]==0 and not m["metric"]
         and 2<=m["epoch"]<=255 and all(sha(src/f)==h for f,h in cfg["inputs"].items()),"wrong image")
    files={k+".v":(src/(k+".v")).read_bytes() for k in RTL if k!="ccl_3d_locator"}
    for k in ("frontier_ccl_v10.v","frontier_locator_v10.v"):files[k]=(src/k).read_bytes()
    files["depth_profile.vh"]=(src/"depth_profile.vh").read_bytes()
    w=wrapper(read(src/"contest_path_v9.v"))
    w=edit(w,"output [23:0] loc_detail);","""output [23:0] loc_detail,
    output [19:0] regions,largest,output [31:0] stat_crc,output [3:0] hits);""")
    w=edit(w,"wire [3:0] reason,objects;","wire [3:0] reason,objects;\n    assign hits=objects;")
    files["tb_desk_core_v10.v"]=encode(w)
    s=chart_port((HERE/"sim_desk_core_v10.cpp").read_bytes()).decode("utf8")
    s=edit(s,"argc==2","argc==3")
    s=edit(s,"const int spacing=0;",'const int spacing=std::atoi(argv[2]);\n        need(spacing==1829 || spacing==0,"invalid cadence");')
    s=edit(s,"d.epoch==1 &&","d.epoch==%u &&"%m["epoch"])
    s=edit(s,"d.ocal==0x09000001","d.ocal==0x%08xu"%m["internal_id"])
    s=s.replace("3*N","5*N").replace("seen*3","seen*5")
    s=edit(s,"(*out)[seen*5+2]=d.confidence;","""(*out)[seen*5+2]=d.confidence;
                    (*out)[seen*5+3]=d.l;
                    (*out)[seen*5+4]=d.r;""")
    s=edit(s,"int sent=0,","unsigned regions=0,largest=0,crc=0,hits=0;\n            int sent=0,")
    s=edit(s,"loc++;loc_flags=","""regions=d.regions;largest=d.largest;crc=d.stat_crc;hits=d.hits;
                    loc++;loc_flags=""")
    s=edit(s,"h[6]={0x56313051u","h[10]={0x56314351u")
    s=edit(s,"unsigned(fg),unsigned(loc_flags)};","unsigned(fg),unsigned(loc_flags),regions,largest,crc,hits};")
    files["sim_desk_core_v10.cpp"]=encode(s)
    return files,dict(parent=parent,grid=m,manifest=sha(root/"component.json"),controller=sha(Path(__file__)),
                      files={k:digest(v) for k,v in files.items()},build=sha(HERE/"build_component_engine.ps1"))

def stage(n,parent):
    d=locate(n)
    files,cfg=source(parent)
    (d/"src").mkdir(parents=True)
    for k,v in files.items():write(d/"src"/k,v)
    write(d/"manifest.json",encode(json.dumps(cfg,indent=2,sort_keys=True)))

def verify(n):
    d=locate(n)
    cfg=json.loads((d/"manifest.json").read_bytes())
    files,b=source(cfg["parent"])
    need(b==cfg and set(files)==set(k.name for k in (d/"src").iterdir()) and
         all((d/"src"/k).read_bytes()==v for k,v in files.items()),"changed row core")
    p=d/"obj/check.exe"
    need(p.resolve()==p and sha(p)==read(d/"signed.txt").strip().lower(),"binary mismatch")
    return d,p,cfg

if __name__=="__main__":
    if len(sys.argv)==3:stage(*sys.argv[1:])
    else:print("VERIFIED",verify(sys.argv[1])[0].name)
