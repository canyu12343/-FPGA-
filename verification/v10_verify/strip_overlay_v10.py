"""Optional E91 locator, only on top of a verified E90 optical grid.

No mutation of the signed source, camera profile, diagnostic firmware or of
the raw, refined disparity and safety paths. A different on-wire ID prevents
an E90 decoder from treating an E91 proposal as an all-pixel component.
"""
from physical_profile_v10 import (ROOT,Path,need,signature,fixed,
    json,cp,RESERVED,struct,binascii)
from copy import deepcopy

RTL=ROOT/"hardware/fpga_core/v10_live/desk_strip_v10.v"
EPOCH=91
NAME="strip_v10"
def identity():
    return {p.name:fixed(p) for p in (Path(__file__),RTL)}

def rebind(parent):
    need(parent["epoch"]==parent["camera"]["cfg_epoch"]==90 and
         parent["wire_id"]==parent["internal_id"]==parent["camera"]["calib_id"] and
         parent["mode"]=="physical" and not parent["measurement_verified"],"E90 required")
    result=deepcopy(parent)
    build=identity()
    digest=signature(json.dumps([NAME,EPOCH,parent["profile_sha256"],build],sort_keys=True).encode())
    code=int(digest[:8],16)
    need(code not in RESERVED and code!=parent["wire_id"],"derived ID")
    # profile_sha256 remains the verified optical parent, not the build ID.
    result.update(locator=NAME,locator_sources=build,locator_sha256=digest,epoch=EPOCH,wire_id=code,internal_id=code)
    result["camera"].update(cfg_epoch=EPOCH,calib_id=code)
    return result

def patch(data,a,b):
    need(data.count(a)==1,"unexpected source: "+a.decode("ascii"))
    return data.replace(a,b)

def overlay(data):
    t=patch(data,b"    frontier_locator_v10 #(",b"""    // E91: filter only the CCL proposal. A malformed row invalidates
    // that proposal; the independent alert/telemetry remain available.
    wire strip_v,strip_sof,strip_eol,strip_hot,strip_fault,base_error,base_valid;
    wire [15:0] strip_q;
    wire [8:0] strip_rows;
    wire [3:0] strip_objects;
    desk_strip_v10 u_strip(
        .clk(clk),.rst_n(pipe_rst_n),
        .in_valid(pg_v),.in_sof(pg_sof),.in_eol(pg_eol),.in_q(pg_disp),.in_conf(pg_conf_u),
        .out_valid(strip_v),.out_sof(strip_sof),.out_eol(strip_eol),.out_fg(strip_hot),
        .out_q(strip_q),.protocol_error(strip_fault),.support_rows(strip_rows));
    assign loc_frame_error=base_error || strip_fault;
    assign loc_result_valid=base_valid && !strip_fault;
    assign loc_obj_valid=strip_fault ? 4'd0 : strip_objects;

    frontier_locator_v10 #(""")
    for a,b in (
        (b".USE_PLANE_SUB((USE_PLANE_GATE != 0) ? 0 : USE_PLANE_SUB)",b".USE_PLANE_SUB(0)"),
        (b".USE_EXTERNAL_FG((USE_PLANE_GATE != 0) ? 1 : 0)",b".USE_EXTERNAL_FG(1)"),
        (b".out_obj_valid(loc_obj_valid)",b".out_obj_valid(strip_objects)"),
        (b".out_frame_error(loc_frame_error), .out_result_valid(loc_result_valid)",
         b".out_frame_error(base_error), .out_result_valid(base_valid)"),
        (b".in_valid(pg_v), .in_sof(pg_sof), .in_eol(pg_eol),\n        .in_disp_q4(pg_disp), .in_fg(pg_fg_u),",
         b".in_valid(strip_v), .in_sof(strip_sof), .in_eol(strip_eol),\n        .in_disp_q4(strip_q), .in_fg(strip_hot),")):
        t=patch(t,a,b)
    return t

def install(files,rom,grid,parent):
    prop=rebind(parent)
    stream=b"".join(cp.grid_datagrams(grid,EPOCH))
    need(len(stream)==10268,"wrong boot length")
    offset=0
    for i in range(10):
        pay=grid[i*1024:(i+1)*1024]
        stop=offset+8+len(pay)
        need(struct.unpack_from("<HBBHH",stream,offset)==(0x55aa,0x10,EPOCH,i,len(pay))
             and stream[offset+8:stop]==pay and
             struct.unpack_from("<H",stream,stop)[0]==binascii.crc_hqx(stream[offset:stop],65535),
             "epoch, payload, or boot CRC")
        offset=stop+2
    need(offset==len(stream),"trailing payload")
    vh=patch(rom["depth_profile.vh"],b"V9_CFG_EPOCH=16'd90;",b"V9_CFG_EPOCH=16'd91;")
    for word in (b"V9_CALIB_ID",b"V9_WIRE_ID"):
        vh=patch(vh,word+b"=32'h%08x;"%parent["wire_id"],word+b"=32'h%08x;"%prop["wire_id"])
    r={k:rom[k] for k in ("required_rows.hex",)}
    r["depth_profile.vh"]=vh
    r["grid_boot.hex"]="".join("%02x\n"%b for b in stream).encode("ascii")
    summary=json.loads(rom["depth_profile.json"])
    summary.update(prop,rom_sha256=signature(r["grid_boot.hex"]),files={k:signature(b) for k,b in r.items()})
    summary["generators"].update(identity())
    r["depth_profile.json"]=(json.dumps(summary,indent=2,sort_keys=True,ensure_ascii=True,allow_nan=False)+"\n").encode()
    files["stereo_vision_top.v"]=overlay(files["stereo_vision_top.v"])
    files[RTL.name]=RTL.read_bytes()
    need(signature(files[RTL.name])==prop["locator_sources"][RTL.name],"modified RTL")
    return r,prop
