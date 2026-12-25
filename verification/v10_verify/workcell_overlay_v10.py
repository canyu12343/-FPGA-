"""E92 staging. Full-component admission before ranking. No sensor access."""
from strip_overlay_v10 import (ROOT,Path,need,fixed,signature,cp,patch,RESERVED,struct,binascii,json)
import strip_overlay_v10 as strip
RTL=ROOT/"hardware/fpga_core/v10_live/workcell_v10.v"
EPOCH=92
NAME="workcell_v10"
def identity():
    return {**strip.identity(),**{p.name:fixed(p) for p in (Path(__file__),RTL)}}
def rebind(parent):
    prop=strip.rebind(parent)
    build=identity()
    digest=signature(json.dumps([NAME,EPOCH,parent["profile_sha256"],build],sort_keys=True).encode())
    code=int(digest[:8],16)
    need(code not in RESERVED and code not in (parent["wire_id"],prop["wire_id"]),"work cell ID")
    prop.update(locator=NAME,locator_sources=build,locator_sha256=digest,
                epoch=EPOCH,wire_id=code,internal_id=code)
    prop["camera"].update(cfg_epoch=EPOCH,calib_id=code)
    return prop

def overlay(data):
    need(b"drain<=8" in data and b"assign closed_blob=other;" in data,"different CCL pipeline")
    return patch(data,b"    assign item[0]=close_en && other[119:100]>=cutoff ? other:180'd0;",
        b"""    workcell_v10 cell_rank(
        .clk(clk),.rst_n(rst_n),.start(start),.closing(close_en),
        .blob(other),.cutoff(cutoff),.admitted(item[0]));""")

def install(files,rom,grid,parent):
    rom,prev=strip.install(files,rom,grid,parent)
    prop=rebind(parent)
    vh=patch(rom["depth_profile.vh"],b"V9_CFG_EPOCH=16'd91;",b"V9_CFG_EPOCH=16'd92;")
    for word in (b"V9_CALIB_ID",b"V9_WIRE_ID"):
        vh=patch(vh,word+b"=32'h%08x;"%prev["wire_id"],word+b"=32'h%08x;"%prop["wire_id"])
    stream=bytearray()
    for i,block in enumerate(cp.grid_datagrams(grid,EPOCH)):
        segment=grid[1024*i:1024*(i+1)]
        expect=struct.pack("<HBBHH",0x55aa,0x10,EPOCH,i,len(segment))+segment
        need(block==expect+struct.pack("<H",binascii.crc_hqx(expect,65535)),"E92 boot CRC")
        stream.extend(block)
    need(len(stream)==10268,"E92 boot length")
    result={"depth_profile.vh":vh,"grid_boot.hex":"".join("%02x\n"%b for b in stream).encode("ascii"),
            "required_rows.hex":rom["required_rows.hex"]}
    summary=json.loads(rom["depth_profile.json"])
    summary.update(prop,rom_sha256=signature(result["grid_boot.hex"]),files={k:signature(b) for k,b in result.items()})
    summary["generators"].update(identity())
    result["depth_profile.json"]=(json.dumps(summary,indent=2,sort_keys=True,ensure_ascii=True,allow_nan=False)+"\n").encode()
    files["frontier_ccl_v10.v"]=overlay(files["frontier_ccl_v10.v"])
    files[RTL.name]=RTL.read_bytes()
    need(signature(files[RTL.name])==prop["locator_sources"][RTL.name],"work cell RTL changed")
    return result,prop
