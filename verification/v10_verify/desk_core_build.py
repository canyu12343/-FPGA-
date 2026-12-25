"""Verified VGA core-only replay with the exact sensor image's boot and port map."""
from camera_board import path,BASE,ROOT,HERE,read,sha,need,write,encode,digest,sys,json,re,Path
import csv

RTL="""ad_census7_omni ccl_3d_locator fwd_line_swap_v5 grid_lut_interp hole_fill_guided
log2_q16_v5 plane_gate_v5 remap_bilinear sgm_5path_wta_fused sgm_feedback_v5 sgm_feedback_v6
zncc11_refine_v6 crc16_ccitt grid_commit_v9 hdmi_hud_quad obstacle_5sector rect_join_v6
remap_scheduler_v6 stereo_sync_align stereo_vision_top turbo_cmap_lut udp_ipg_pacer udp_packet_framer
grid_boot_v9 sgm_min_cache_v9""".split()

def wrapper(p):
    def cut(a,b):
        need(p.count(a)==p.count(b)==1,"tap anchor")
        return p[p.index(a):p.index(b,p.index(a))].strip()
    return """module tb_desk_core_v10(
    input clk,rst,fire,sof,eol,input [7:0] raw_l,raw_r,input [31:0] current_id,input [63:0] tick,
    output booted,boot_failure,frame_ready,ready,v,first,last,
    output [7:0] l,r,confidence,output [15:0] q,epoch,
    output [31:0] ofid,ocal,admitted,done,drops,output [3:0] join_errors,
    output loc_v,loc_bad,loc_result,output [23:0] loc_detail);
    wire [3:0] reason,objects;
    wire [11:0] bx0,by0,bx1,by1;
    wire signed [31:0] txmm,tymm,tzmm;
    `include "depth_profile.vh"
    localparam W=V9_IMG_W,H=V9_IMG_H;
    """+cut("wire rx_valid,","wire launch,")+"""
    """+cut("stereo_vision_top #","contest_join_v9 #")+"""
endmodule
"""
def locate(n):
    need(re.fullmatch(r"desksim_\d{8}_\d{6}_\d{3}",n),"id")
    return ROOT/".sim_out/v10"/n

def design(src):
    d=path(src);p=d/"src"
    m=json.loads(read(d/"camera.json"))
    need(m["name"]==src and m["profile"]=="diagnostic_exposure" and
         all(sha(p/n)==h for n,h in m["inputs"].items()),"parent changed")
    files={n+".v":(p/(n+".v")).read_bytes() for n in RTL}
    files["depth_profile.vh"]=(p/"depth_profile.vh").read_bytes()
    files["tb_desk_core_v10.v"]=encode(wrapper(read(p/"contest_path_v9.v")))
    files["sim_desk_core_v10.cpp"]=(HERE/"sim_desk_core_v10.cpp").read_bytes()
    return files,dict(parent=src,parent_manifest=sha(d/"camera.json"),
        source={k:digest(v) for k,v in files.items()},controller=sha(Path(__file__)),
        build=sha(HERE/"build_desk_core.ps1"),grid=sha(p/"grid_boot.hex"))

def stage(n,s):
    d=locate(n)
    files,cfg=design(s)
    (d/"src").mkdir(parents=True)
    for name,b in files.items():write(d/"src"/name,b)
    write(d/"design.json",encode(json.dumps(cfg,sort_keys=True,indent=2)))

def verify(n):
    d=locate(n)
    cfg=json.loads(read(d/"design.json"))
    files,expected=design(cfg["parent"])
    need(d.resolve()==d and cfg==expected and {f.name for f in (d/"src").iterdir()}==set(files)
         and all((d/"src"/k).read_bytes()==b for k,b in files.items()),"changed harness")
    p=d/"obj/check.exe"
    need(p.resolve()==p and sha(p)==read(d/"signed.txt").strip().lower(),"changed binary")
    return d,p,cfg

if __name__=="__main__":
    if len(sys.argv)==3:stage(*sys.argv[1:])
    else:print("VERIFIED",verify(sys.argv[1])[0].name)
