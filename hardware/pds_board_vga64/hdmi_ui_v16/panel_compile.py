"""Compose the status ribbons into a fresh copy of the verified HDMI preview.

Only static logic, no writes to the source snapshot, no rendering on the PC
during operation. Literal vector selects deliberately use LUTs instead of
taking any of the remaining frame-memory blocks for read-only font data.
"""
from pathlib import Path
import hashlib
import numpy as np
from panel_art import contents,ROOT

HERE=Path(__file__).parent
BADGE="view_badge_v11.v"
PREVIEW="contest_view_v11.v"
PANEL="panel_hud_v16.v"


def muxrom(name,values,width,abits):
    """Three registered selects. Each page has 256 words in bit-sliced form."""
    a=np.asarray(values,dtype=np.uint16).reshape(-1)
    if len(a)!=1<<abits or a.max()>=1<<width or not (12<abits<=16):
        raise ValueError(name)
    pages=1<<(abits-8)
    groups=pages//16
    s=[f"module {name}(input wire clk, input wire [{abits-1}:0] addr, output reg [{width-1}:0] q);",
       f"    reg [{abits-9}:0] a1;",f"    reg [{abits-13}:0] a2;",
       f"    reg [{pages*width-1}:0] word;",f"    reg [{groups*width-1}:0] bundle;"]
    bits={}
    select=[]
    for pointer in range(pages):
        chunk=a[256*pointer:256*(pointer+1)]
        logic=[]
        for bit in reversed(range(width)):
            mask=int.from_bytes(np.packbits((chunk>>bit)&1,bitorder="little").tobytes(),"little")
            if not mask or mask==(1<<256)-1:
                logic.append("1'b"+str(mask&1))
                continue
            if mask not in bits:
                ref=f"p{len(bits)}"
                bits[mask]=ref
                s.append(f"    localparam [255:0] {ref}=256'h{mask:064x};")
            logic.append(bits[mask]+"[addr[7:0]]")
        select.append(f"        word[{width*pointer}+:{width}]<={{"+",".join(logic)+"};")
    # Concatenations guarantee that the two indexed selects are just muxes,
    # without a variable multiply in the pixel clock domain.
    s+=["    always @(posedge clk)begin",f"        a1<=addr[{abits-1}:8];",
        f"        a2<=a1[{abits-9}:4];"]+select
    for group in range(groups):
        s.append(f"        case(a1[3:0])")
        for j in range(16):
            s.append(f"            {j}:bundle[{width*group}+:{width}]<=word[{width*(16*group+j)}+:{width}];")
        s.append("        endcase")
    s.append("        case(a2)")
    for j in range(groups):s.append(f"            {j}:q<=bundle[{width*j}+:{width}];")
    s+=["        endcase","    end","endmodule"]
    return "\n".join(s)+"\n"


def literal_hud():
    files,count,layers,palette,heat=contents()
    if layers!=1024:raise RuntimeError(f"font tile count {count} outside 10-bit ID")
    src=(HERE/"panel_hud.v.in").read_text(encoding="utf-8")
    if src.count("// INSERT_SWATCH")!=1:raise ValueError("palette")
    src=src.replace("// INSERT_SWATCH",palette.replace("\n","\n                "))
    for suffix,key,width,abits in (("map","map",10,13),("tiles","atlas",8,16),("digits","digits",4,13)):
        words=[int(t,16) for t in files["ui_"+key+".hex"].splitlines()]
        src+=muxrom("panel_"+suffix+"_v16",words,width,abits)
    return src.encode("ascii"),heat,dict(tiles=count,capacity=layers,
        lookup_sha256={n:hashlib.sha256(b).hexdigest() for n,b in files.items()})


BADGE_TAIL="""    reg frame_corner;
    wire [23:0] hud_ink;
    wire [9:0] zones=(!live || !active[207] || active[203:202]==2'b11)
        ? 10'h3ff : active[201:192];
    panel_hud_v16 ribbon(pix,prst,x,y,select_bank,live,has && live,
        x_neg,y_neg,x_bcd,y_bcd,z_bcd,zones,hud_ink);
    always @(posedge pix) begin
        frame_corner<=!prst && live && mark;
        overlay<=!prst && (y<120 || y>=600 || (live && mark));
    end
    assign ink=frame_corner ? 24'h4ae1c0 : hud_ink;
endmodule
"""


def replace(s,before,after):
    if s.count(before)!=1:raise ValueError("unrecognized source "+before)
    return s.replace(before,after)


def build(raw):
    hud,heat,meta=literal_hud()
    badge=raw[BADGE].decode().replace("\r\n","\n")
    badge=(badge[:badge.index("    function [34:0] glyph;")]
           +badge[badge.index("    wire [9:0] v=y-10'd120;"):badge.index("    function [23:0] zone;")]
           +BADGE_TAIL)
    badge=replace(badge,"output reg [23:0] ink","output wire [23:0] ink,input wire live")
    badge=replace(badge,' "RAW" remains the hardware vote.'," Colors show the hardware vote.")
    view=raw[PREVIEW].decode().replace("\r\n","\n")
    view=(view[:view.index("    wire [7:0] v=sample")]+"""    function [23:0] shade_v16;
        input [4:0] code;
        begin
            case(code)
                """+heat.replace("\n","\n                ")+"""
                default:shade_v16=24'h06101a;
            endcase
        end
    endfunction
"""+view[view.index("    reg [3:0] age;"):])
    view=replace(view,"x,y,overlay,ink);","x,y,overlay,ink,live);")
    view=replace(view,"pattern<=bar[2] || !live;","pattern<=bar[2];")
    view=replace(view,"else if(!window)rgb<=0;","else if(!window || !live)rgb<=24'h06101a;")
    view=replace(view,"side ? palette(v)","side ? shade_v16(sample[8:4])")
    return {BADGE:badge.encode(),PREVIEW:view.encode(),PANEL:hud},meta


if __name__=="__main__":
    # A diagnostic, never a programming directory.
    source=ROOT/"hardware/pds_board_vga64"/"contest_v11"
    d=ROOT/".sim_out/v11/display_ui/rtl"
    d.mkdir(parents=True,exist_ok=True)
    panel,manifest=build({k:(source/k).read_bytes() for k in (BADGE,PREVIEW)})
    panel["view_cell_v11.v"]=(source/"view_cell_v11.v").read_bytes()
    for name,blob in panel.items():(d/name).write_bytes(blob)
    print(manifest)
