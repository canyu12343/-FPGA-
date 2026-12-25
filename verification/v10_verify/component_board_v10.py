"""Stage a separate VGA candidate. Reuse the qualified row grid, clocks,
electrical constraints, address binding and pinout. No in-place overrides.
The region UART has its own type and can never assert a calibration ID.
"""
from row_board_v10 import (check as grid_check,path,ARCHIVE,sha,read,encode,patch,
    digest,need,write,datetime,elaborate,mac_test,inspect,receiver,ROOT,HERE,
    sys,struct,os,zlib,json,Path,re,contextlib,io)
from chart_build_v10 import edit
CORE=ROOT/"hardware/fpga_core"
BLOCKS=("frontier_ccl_v10.v","frontier_locator_v10.v","region_record_v10.v")

def add_uart(s):
    s=edit(s,"input wire [175:0] camera","input wire [175:0] camera,region")
    s=edit(s,"reg have_camera;","""reg have_camera;
    reg [175:0] region_slot;
    reg have_region,region_overwrite;""")
    s=edit(s,"wire [3:0] matches_request;","""wire taking_region=taking_reply && !have_reply && !have_camera && have_region;
    wire missed_region=committed && have_region && !taking_region;
    wire [3:0] matches_request;""")
    s=edit(s,"have_reply<=0;have_camera<=0;","""have_reply<=0;have_camera<=0;
            have_region<=0;region_overwrite<=0;""")
    s=edit(s,"stream<=camera_slot;left<=22;tail<=2;out_crc<=16'hffff;have_camera<=0;",
    """stream<=camera_slot;left<=22;tail<=2;out_crc<=16'hffff;have_camera<=0;
            end else if(have_region)begin
                stream<=region_slot;left<=22;tail<=2;out_crc<=16'hffff;have_region<=0;""")
    return edit(s,"if(camera_valid)begin","""if(committed)begin
                if(missed_region)region_overwrite<=1;
                region_slot<={region[175:168],region_overwrite || missed_region,region[166:0]};
                have_region<=1;
            end
            if(camera_valid)begin""")

def add_core(s):
    s=edit(s,"output wire [23:0] loc_details_v10,","""output wire [23:0] loc_details_v10,
    output wire [19:0] loc_regions,loc_largest,
    output wire [31:0] loc_hash,""")
    s=edit(s,"ccl_3d_locator #(","""assign loc_largest=loc_area_u;
    frontier_locator_v10 #(""")
    return edit(s,".out_area(loc_area_u),",""".out_components(loc_regions),.out_stat_crc(loc_hash),
        .out_area(loc_area_u),""")

def add_path(s):
    s=edit(s,"output wire [87:0] meter_info","""output wire [87:0] meter_info,
    output wire [175:0] region""")
    s=edit(s,"wire [3:0] objects;","""wire [3:0] objects;
    wire [19:0] regions,largest;
    wire [31:0] stat_crc;
    region_record_v10 #(.EPOCH(V9_CFG_EPOCH)) region_tap(
        clk,rst,launch,cancel,commit,current_id,loc_v,loc_result,loc_bad,
        loc_detail,regions,largest,stat_crc,objects,region);""")
    return edit(s,".loc_details_v10(loc_detail),",""".loc_regions(regions),.loc_largest(largest),.loc_hash(stat_crc),
        .loc_details_v10(loc_detail),""")

def add_top(s):
    s=edit(s,"wire committed;","wire [175:0] region;\n    wire committed;")
    s=edit(s,"new_g,meter_info);","new_g,meter_info,region);")
    return edit(s,",status_cam);",",status_cam,region);")

def source(d,local,parent):
    p=path(parent)
    need(p!=d and p.resolve()==p,"bad grid origin")
    prior=grid_check(p,local)
    m=prior["grid"]
    need(prior["profile"]=="row_diagnostic" and m["wire_id"]==0 and not m["metric"],"diagnostic only")
    src=p/"src"
    files={t.name:t.read_bytes() for t in src.iterdir()}
    del files["ccl_3d_locator.v"]
    for f in BLOCKS:
        need(f not in files,"unexpected source")
        files[f]=(CORE/f).read_bytes()
    for module,fn in (("latency_uart_v9",add_uart),("stereo_vision_top",add_core),
                      ("contest_path_v9",add_path),("contest_board_v9",add_top)):
        name=module+".v"
        files[name]=encode(fn(read(src/name)))
    files["depth_profile.vh"]=encode(patch(read(src/"depth_profile.vh"),
        (src/"grid_boot.hex").as_posix(),(d/"src/grid_boot.hex").as_posix()))
    cfg=dict(name=d.name,seed=int(d.name[-1]),parent=parent,parent_manifest=sha(p/"row.json"),
             grid=m,profile="component_diagnostic",receiver=prior["receiver"],
             inputs={k:digest(b) for k,b in files.items()},controller=sha(Path(__file__)))
    return cfg,files

def identity(d,local,parent):
    cfg,items=source(d,local,parent)
    need(d.resolve()==d and not any((d/f).exists() for f in ("camera.json","row.json")) and
         set(f.name for f in (d/"src").iterdir())==set(items)
         and all((d/"src"/k).read_bytes()==v for k,v in items.items()),"source drift")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",read(d/"elab.log")),
         "top connectivity")
    cfg["elab"]=sha(d/"elab.log")
    cfg["mac_reference"]=inspect(d,local,receiver(local))
    return cfg

def check(d,local):
    r=json.loads((d/"component.json").read_bytes())
    need(r==identity(d,local,r["parent"]),"changed build")
    return r

def stage(local,parent,seed):
    need(seed in ("1","2","3"),"seed")
    d=path("camera_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+seed)
    _,files=source(d,local,parent)
    (d/"src").mkdir(parents=True)
    print(d.name,flush=True)
    for k,v in files.items():write(d/"src"/k,v)
    elaborate(d)
    mac_test(d)
    rec=identity(d,local,parent)
    write(d/"component.json",encode(json.dumps(rec,sort_keys=True,indent=2)))
    check(d,local)
    print("PASS component",rec["grid"]["epoch"],sha(d/"component.json"))

if __name__=="__main__":
    if len(sys.argv)==4:stage(*sys.argv[1:])
    elif len(sys.argv)==3:print("VERIFIED",check(path(sys.argv[2]),sys.argv[1])["name"])
    else:raise ValueError("LOCAL GRID SEED or LOCAL ID")
