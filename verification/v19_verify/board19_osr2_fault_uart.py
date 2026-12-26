"""Demonstrate the no-VSYNC startup-diagnostic gap at the UART pin.

The first instance uses the exact status wiring of the staged Guard42 top.
The second instance keeps it and adds one proposed C0 heartbeat request.
Only the second instance is changed. No production RTL, project or bitfile is
written. The sensor and HDMI inputs are modeled, not an actual COM capture.
"""
import argparse
import binascii
import json
import os
from pathlib import Path
import re

from board19_osr2_guard_pins import location, run_path
import board19_osr2_startup as startup
from board19_pins import change, check, sha, raw, create, command


DECL = br"""
module diagnostic(input clk,rst,camera_startup_fault,pair_ready,query_reply,output uart_tx);
    wire stream_ok=0,committed=0,uart_rx=1,query_ready;
    wire ae_locked=0,flip_hw_ok=0,vts_locked=0;
    wire [9:0] gain_q4=0;
    wire [19:0] exp_q4=0;
    wire [15:0] vts_app=0,first_addr=16'h3036;
    wire [7:0] first_expected=8'h62,first_actual=8'h69;
    wire [1:0] first_bus=1,retry_count=0;
    wire [3:0] init_err_flags=8,join_errors=0;
    wire cam1_ok=0,cam2_ok=0,init_done=1,vts_fault=0,vts_req=0;
    wire [87:0] meter_info=0;
    wire [31:0] pair_id=0,commit_id=0,commit_start=0;
    wire [159:0] report=16'h39a5;
    wire [63:0] mono_time=0;
    wire [175:0] region=0,guard_frame=16'h5fa5;
"""
HEARTBEAT = br"""
    // Diagnostic proposal only. The status mux stays C0. No fake pairs,
    // committed frames, optical IDs, or changes to HDMI query semantics.
    parameter integer PULSE_DIV=13500000;
    reg [23:0] next_pulse;
    wire startup_notice=camera_startup_fault && next_pulse==0 && !committed && !pair_ready;
    always @(posedge clk)begin
        if(rst || !camera_startup_fault || pair_ready || committed)next_pulse<=0;
        else if(!next_pulse)next_pulse<=PULSE_DIV-1;
        else next_pulse<=next_pulse-1'b1;
    end
"""
BENCH = br"""
module check_tx #(parameter integer WHICH=0)(input wire clk,tx);
    integer i,j=0;
    reg [191:0] line;
    initial forever begin
        @(negedge tx);
        if(j==0)line=0;
        repeat(14)@(negedge clk);
        if(tx!==0)$fatal(1,"start bit missing");
        for(i=0;i<8;i=i+1)begin
            repeat(29)@(negedge clk);
            line[8*j+i]=tx;
        end
        repeat(29)@(negedge clk);if(tx!==1)$fatal(1,"stop 1");
        repeat(29)@(negedge clk);if(tx!==1)$fatal(1,"stop 2");
        if(j==23 || j==19 && line[15:0]==16'h39a5)begin
            $display("PACKET %0d %048h",WHICH,line);j=0;
        end
        else j=j+1;
    end
endmodule
module witness_test;
    reg clk=0,rst=1,bad=0,pair_ready=0,query=0;
    always #1 clk=~clk;
    wire legacy,proposed;
    diagnostic normal(clk,rst,bad,pair_ready,query,legacy);
    corrected #(.PULSE_DIV(20000)) trial(clk,rst,bad,pair_ready,query,proposed);
    check_tx #(.WHICH(0)) m0(clk,legacy);
    check_tx #(.WHICH(1)) m1(clk,proposed);
    integer count=0;
    always @(posedge clk)if(trial.startup_notice)begin
        $display("NOTICE %0d",count);
    end
    always @(negedge clk)count=count+1;
    initial begin
        repeat(4)@(negedge clk);rst=0;
        repeat(23000)@(negedge clk);
        // Failed startup, no PCLK pairs. HDMI query competes for the UART.
        bad=1;query=1;@(negedge clk);query=0;
        repeat(55000)@(negedge clk);bad=0;
        repeat(23000)@(negedge clk);
        // With an actual new pair the original C0 is still emitted once.
        pair_ready=1;@(negedge clk);pair_ready=0;
        repeat(18000)@(negedge clk);
        if(!legacy || !proposed || m0.j || m1.j)$fatal(1,"incomplete report");
        $display("END");$finish;
    end
endmodule
"""


def recipe(d):
    verified = startup.verify(d)
    src = d/"src"
    top = raw(src/"contest_board_v9.v")
    check(top.count(b"cam_por[19] && !camera_startup_fault")==2 and
          b"REJECT case=3 eye=1 reg=3036 flags=8" in
          raw(location(d,"startup")/"guard/events.txt"),"startup negative missing")
    body = top[top.index(b"    wire verified=ae_locked"):]
    check(body.strip().endswith(b"endmodule"),"unexpected standalone status fragment")
    modified = change(DECL,b"module diagnostic",b"module corrected")+HEARTBEAT
    modified += change(body,b"committed || (pair_ready && !stream_ok),status_cam",
                       b"committed || (pair_ready && !stream_ok) || startup_notice,status_cam")
    controls = {n:raw(src/n) for n in ("latency_uart_v9.v","uart_tx_8n2.v")}
    controls["check.sv"] = DECL+body+modified+BENCH
    return controls, verified


def execute(d):
    folder = location(d,"fault_uart")
    fixtures, _ = recipe(d)
    folder.mkdir()
    for filename,data in fixtures.items():
        create(folder/filename,data)
    oss = Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env = dict(os.environ,PATH=os.pathsep.join([str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    command([oss/"bin/iverilog.exe","-g2012","-s","witness_test","-o","test.vvp",
             *fixtures],folder,env,folder/"compile.log")
    command([oss/"bin/vvp.exe","test.vvp"],folder,env,folder/"events.txt")


def inspect(d,seal=False):
    folder = location(d,"fault_uart")
    fixtures, verified = recipe(d)
    check(all(raw(folder/n)==b for n,b in fixtures.items()),"changed status test")
    text = raw(folder/"events.txt").decode("ascii")
    check(text.count("END")==1 and "FATAL" not in text and "ERROR" not in text,"test incomplete")
    notices = [int(i) for i in re.findall(r"^NOTICE (\d+)",text,re.M)]
    check(notices==[23004,43004,63004],"incorrect simulated heartbeat interval")
    observed = []
    for i in range(2):
        frames = [bytes.fromhex(t)[::-1] for t in re.findall(
            rf"^PACKET {i} ([0-9a-f]{{48}})",text,re.M)]
        check(all((f==b"\xa5\x39"+bytes(22) if f[1]==0x39 else
                   binascii.crc_hqx(f[:22],0xffff)==int.from_bytes(f[22:],"little"))
                  for f in frames),"CRC mismatch")
        observed.append(frames)
    check([f[1] for f in observed[0]]==[0x5f,0x39,0x4d] and
          [f[1] for f in observed[1]]==[0x4d,0x5f,0x4d,0x4d,0x39,0x4d],"incorrect arbitration")
    query, legacy, fault = observed[0]
    check(observed[1]==[fault,query,fault,fault,legacy,fault] and fault[:2]==b"\xa5\x4d" and
          fault[21]==0xc0 and fault[15:19]==b"\x69\x62\x36\x30" and
          fault[14]==0x48 and int.from_bytes(fault[2:10],"little")==0,"wrong diagnostic")
    result = dict(run=d.name,checker=sha(raw(Path(__file__))),startup=verified,
                  inputs={n:sha(raw(folder/n)) for n in (*fixtures,"test.vvp","events.txt")},
                  expected_notices=notices,baseline_reports_before_pair=0,
                  proposed_reports_before_pair=3,simulated_divisor=20000,
                  production_changed=False,hardware=False,external_pass=None)
    record = json.dumps(result,sort_keys=True,indent=2).encode("ascii")
    if seal:
        create(folder/"fault.json",record)
    check(raw(folder/"fault.json")==record,"changed UART evidence")
    return sha(record)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("--simulate",action="store_true")
    args = parser.parse_args()
    target = run_path(args.run)
    if args.simulate:
        execute(target)
    print("PASS synthetic diagnostic baseline 0, alternate 3, HDMI reply intact",inspect(target,args.simulate))
