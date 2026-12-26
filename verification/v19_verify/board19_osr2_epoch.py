"""Guard42 long-demo register tests at natural low-word wrap boundaries.

Synthetic initial states accelerate the clock and counter epochs. The active
line length and full 640 by 480 stats transfer are unchanged. Also replay
the V9 stale-ticket UART test with the staged V19 UART and all extra inputs
tied inactive. There is no physical elapsed-time claim or board access.
"""
import argparse
import binascii
import json
import os
from pathlib import Path
import struct

from board19_osr2_guard_pins import location, run_path, suite
from board19_pins import raw, sha, check, create, change, command

OLD = Path(__file__).resolve().parent.parent/"v9_verify/tb_latency_slots_v9.sv"
STATS = br"""
module tb_epoch;
    reg clk=0,rst=1,href=0,vl=0,vr=0,launch=0,commit=0,loc=0;
    reg valid=0,first=0,eol=0;
    wire [63:0] now_tick,tl,tr;
    wire [31:0] left_h,right_h,fid;
    wire signed [31:0] delta;
    wire signed [15:0] lines;
    wire paired;
    wire [511:0] cert;
    wire ready;
    wire [2:0] lamps;
    integer i;
    reg [63:0] first_tick,location_tick;
    always #1 clk=~clk;
    pair_timestamp_v6 #(.MEASURE_HREF(1),.LINE_CYCLES(1306),.MAX_SKEW_CYC(321256)) pts(
        .clk(clk),.rst_n(!rst),.cam1_vs_tog_async(vl),.cam2_vs_tog_async(vr),
        .mono_time(now_tick),.pair_valid(paired),.pair_id(fid),
        .pair_t_left(tl),.pair_t_right(tr),.pair_dt_cyc(delta),.pair_dline(lines),
        .href_left_async(href),.href_right_async(href),.line_left(left_h),.line_right(right_h));
    contest_stats_v9 #(.W(640),.H(480),.CALIBRATED(1)) stats(
        .clk(clk),.rst(rst),.launch(launch),.abort_frame(1'b0),.commit(commit),.allow(1'b1),
        .start_tick(tl),.now_tick(now_tick),.dt(delta),.line_l(left_h),.line_r(right_h),
        .valid(valid),.first(first),.eol(eol),.q(16'd4750),.conf(8'd2),
        .loc_valid(loc),.loc_ok(1'b1),.loc_error(1'b0),.loc_found(1'b0),
        .x0(12'd0),.y0(12'd0),.x1(12'd0),.y1(12'd0),.xmm(0),.ymm(0),.zmm(0),
        .cert(cert),.ready(ready),.lamps(lamps));
    initial begin
        repeat(4)@(negedge clk);rst=0;
        // Drive a true HREF period across a 32-bit timestamp rollover.
        pts.mono_time=64'h00000001fffffe00;
        href=1;repeat(5)@(negedge clk);
        href=0;repeat(1301)@(negedge clk);
        href=1;repeat(5)@(negedge clk);
        href=0;repeat(12)@(negedge clk);
        if(left_h!==1306 || right_h!==1306)$fatal(1,"HREF interval lost");
        // The two SOF stamps straddle another rollover. Also wrap frame ID.
        pts.mono_time=64'h00000002ffffffce;
        pts.pair_id=32'hffffffff;
        vr=1;repeat(104)@(negedge clk);vl=1;
        wait(paired===1'b1);@(negedge clk);
        if(fid!==0 || tr[63:32]!==2 || tl[63:32]!==3 || delta!==104 || lines!==0)
            $fatal(1,"pair straddling wrap");
        // Advance to an exposure whose depth samples cross another rollover.
        pts.mono_time=64'h00000003fffe0000;
        vl=0;repeat(77)@(negedge clk);vr=0;
        wait(paired===1'b1);@(negedge clk);
        if(fid!==1 || delta!==-77 || lines!==0)$fatal(1,"frame following wrap");
        launch=1;@(negedge clk);launch=0;
        first_tick=now_tick;valid=1;
        for(i=0;i<307200;i=i+1)begin
            first=(i==0);eol=(i%640==639);
            @(negedge clk);
        end
        valid=0;first=0;eol=0;
        location_tick=now_tick;loc=1;@(negedge clk);loc=0;
        repeat(8)@(negedge clk);
        if(!ready || tl[63:32]!==3 || now_tick[63:32]!==4 ||
            cert[511:448]!==tl || cert[447:416]!==-77 ||
            cert[383:352]!==location_tick-tl ||
            cert[351:320]!==now_tick-first_tick ||
            cert[31:0]!==now_tick-tl || cert[255:240]!==16'd4750)
            $fatal(1,"certificate width or modular delta invalid");
        commit=1;@(negedge clk);commit=0;
        if(lamps!==3'b100)$fatal(1,"danger lamps not held");
        stats.lamp_age=1349999;@(negedge clk);
        if(lamps!==3'b110)$fatal(1,"stale lamps not revoked");
        $display("PASS HREF SOF frame ID certificate and alert expiry");
        $finish;
    end
    initial begin #800000;$fatal(1,"timeout");end
endmodule
"""


def recipe(d):
    reference = suite(d)
    bench = change(raw(OLD),b"committed,fid,stamp,now_tick);",
                   b"committed,fid,stamp,now_tick,1'b0,176'd0,176'd0,1'b0,176'd0,);")
    rows = [(4,0x7000),(5,0xfffff000),(6,0xf000),(7,0xff000000),
            (8,0xf8000),(9,0xf9000),(10,0xfa000),(11,0xfb000),(12,0xfc000),(16,0xfd000)]
    def frame(i,t):
        prefix = struct.pack("<HIII",0x3aa5,i,0x31415900+i,t)
        return prefix+struct.pack("<H",binascii.crc_hqx(prefix,0xffff))
    data = b"".join(frame(i,t) for i,t in rows)
    required = ("latency_uart_v9.v","uart_tx_8n2.v","pair_timestamp_v6.v","contest_stats_v9.v",
                "obstacle_5sector.v")
    files = {n:raw(d/"src"/n) for n in required}
    files.update({"epoch.sv":STATS,"slots.sv":bench,
                  "slot.hex":"".join(f"{v:02x}\n" for v in data).encode("ascii")})
    return files, reference


TESTS = {"tb_epoch":"PASS HREF SOF frame ID certificate and alert expiry",
         "tb_latency_slots_v9":"PASS slots, full epoch wrap, stale at commit, busy retry and atomic eviction"}


def execute(d,folder):
    files, _ = recipe(d)
    for name,data in files.items():
        create(folder/name,data)
    oss = Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env = dict(os.environ,PATH=os.pathsep.join([str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    for top in TESTS:
        command([oss/"bin/iverilog.exe","-g2012","-s",top,"-o",top+".vvp",
                 *(name for name in files if name.endswith((".v",".sv")))],
                folder,env,folder/(top+".log"))
        command([oss/"bin/vvp.exe",top+".vvp"],folder,env,folder/(top+".txt"))


def inspect(d,folder,seal=False):
    sources, reference = recipe(d)
    check(all(raw(folder/name)==data for name,data in sources.items()),"epoch fixture changed")
    records = {name:sha(raw(folder/name)) for name in sources}
    for top,message in TESTS.items():
        for extension in (".log",".vvp",".txt"):
            records[top+extension] = sha(raw(folder/(top+extension)))
        log = raw(folder/(top+".txt")).decode("ascii")
        check(message in log and "ERROR" not in log and "FATAL" not in log,"incomplete "+top)
    report = dict(run=d.name,suite=reference,files=records,accelerated_epochs=True,hardware=False,
                  checker=sha(raw(Path(__file__))),external_pass=None)
    body = json.dumps(report,sort_keys=True,indent=2).encode("ascii")
    if seal:
        create(folder/"epoch.json",body)
    check(raw(folder/"epoch.json")==body,"long-window receipt mismatch")
    return sha(body)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("--simulate",action="store_true")
    args = parser.parse_args()
    target = run_path(args.run)
    root = location(target,"epoch")
    if args.simulate:
        root.mkdir()
        execute(target,root)
    print("PASS digital epochs",inspect(target,root,args.simulate))
