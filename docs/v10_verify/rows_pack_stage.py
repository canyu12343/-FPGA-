"""Isolated OSR1 TX transport for VGA E89, full-frame CRC and row samples.
Wiring is inherited from the selected dedicated-port build, never copied back.
"""
from pace_pins_v10 import (UNIT,QUEUE,read,edit,encode,digest,need,Path,ROOT,HERE,sha)
PACK=UNIT/"row_pack_v10.v"
PACER=UNIT/"slot_pacer_v10.v"
MAC="contest_mac_v9.v"
def pack_mac(s):
    start=s.index("module contest_mac_v9")
    header="// OSR1. VGA 256 tuples / block, 64 x 21 bytes. Full frame CRC stays at 56 bits per pixel.\n"
    s=header+s[start:]
    for a,b in (("output reg [7:0] address","output wire [7:0] address"),
                ("COUNT=W*H/192","COUNT=W*H/256"),
                ("32'h4f534339","32'h4f535231"),
                ("8'd6,8'd7,8'd2","8'd6,8'd21,8'd3"),
                ("reg [2:0] phase;","""wire [7:0] packed_byte;
    row_pack_v10 serial(clk,rst,start && !busy,busy && pos>=146 && pos<1490,
                         sample,address,packed_byte);"""),
                ("busy<=0;done<=0;address<=0;pos<=0;phase<=0;","busy<=0;done<=0;pos<=0;"),
                ("busy<=1;pos<=0;address<=0;phase<=0;","busy<=1;pos<=0;")):
        s=edit(s,a,b)
    i=s.index("                    case(phase)")
    j=s.index("                end\n                if(pos==1505)",i)
    s=s[:i]+"                    oct<=packed_byte;\n"+s[j:]
    need("phase" not in s and "address<=" not in s,"MAC template changed")
    return encode(read(PACK)+"\n"+s)

def pack_queue(s,period=3220,hi=6):
    need((period,hi)==(3220,6),"OSR1 fixed cadence")
    for a,b in (("192-pixel","256-pixel"),("BLOCKS=W*H/192","BLOCKS=W*H/256"),
         ("(addr==191)","(addr==255)"),("addr<=addr==191 ? 0:addr+1'b1;","addr<=addr+1'b1;"),
         ("wire start=issue;",f"""wire start=issue;
    wire can_send,pacing_drain;
    slot_pacer_v10 #(.PERIOD({period}),.HIGH({hi}))
        pacer(tx,trst,start,ws2,rp,can_send,pacing_drain);"""),
         ("issue<=!empty && !busy && !done && !issue;",
          "issue<=can_send && !empty && !busy && !done && !issue;")):
        s=edit(s,a,b)
    need("192" not in s and "191" not in s,"obsolete block count")
    return encode(read(PACER)+"\n"+s)
