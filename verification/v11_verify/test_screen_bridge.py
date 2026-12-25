"""Use the exact staged MS7210, ROM, DDR pads and PDS primitives. No hardware access."""
import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import subprocess
import os
import screen_build as source
from screen_build import MONITOR, check, sha, read
sys.path.insert(0, str(MONITOR))
import test_probe as probe

WIRE = MONITOR/"tb_probe_bus.sv"
PAD = MONITOR/"tb_probe_pads.sv"
PADS = """
    wire [26:0] pads;
    reg [26:0] video=0, previous=0;
    wire pin,verified,stopped;
    reg pix=0;
    wire [5:0] step=uut.step;
    display_bridge_v14 #(.COOLDOWN(11)) uut(
        clk,rst,pix,video,scl,sda,ready,pin,pads,verified,stopped);
    defparam uut.setup.Q=5,uut.setup.STRETCH=22,uut.setup.RESET_LENGTH=24,
             uut.setup.SETTLE=160,uut.setup.POLL=125;
    // Hold DE/HS/VS and RGB together on both half-cycles across I2C faults.
    integer count=0;
    always begin
        video=count<27 ? (27'd1<<count) : $random;
        #4; pix=1;
        #2; if(count>1 && (pin!==0 || pads!==previous)) $fatal(1,"launch");
        #3; pix=0;
        #2; if(count>1 && (pin!==1 || pads!==previous)) $fatal(1,"capture");
        previous=video;
        count=count+1;
    end
"""

SCENES = """
    integer j;
    task automatic reset_board;
        begin
            @(negedge clk); rst=1; repeat (6) @(negedge clk);
            if ({verified,stopped,ready,uut.retries}!==5'd0) $fatal(1,"reset");
            rst=0;
        end
    endtask
    task automatic nack;
        begin
            begin_msg(); expect_byte(8'hb2,0); end_msg();
            wait(uut.code==1); @(negedge clk);
            if(verified!==0) $fatal(1,"status without poll");
        end
    endtask
    task automatic initialize;
        begin
            reg_write(3,8'h5a); reg_read(3,8'h5a);
            for(j=0;j<49;j=j+1) begin
                idx=j; #1; reg_write(cmd[23:8],cmd[7:0]);
                if({verified,stopped}!==2'b00) $fatal(1,"early pass");
            end
            reg_read(16'h0502,8'h81);
            wait(verified==1); @(negedge clk);
            if(stopped!==0 || !ready || uut.raw_status!==8'h81) $fatal(1,"poll");
        end
    endtask
    initial begin #8000000; $fatal(1,"timeout"); end
    initial begin
        reset_board();
        nack(); wait(ready==0);
        if(uut.retries!==1 || stopped!==0) $fatal(1,"retry 1");
        initialize();
        nack(); wait(ready==0);
        if(uut.retries!==2 || stopped!==0) $fatal(1,"retry 2");
        reg_write(3,8'h5a); reg_read(3,8'ha5);
        wait(uut.code==4); wait(ready==0);
        if(uut.retries!==3 || stopped!==0 || verified!==0) $fatal(1,"retry 3");
        nack();
        repeat(500) @(posedge clk);
        if(verified!==0 || stopped!==1 || uut.retries!==3 || uut.code!==1)
            $fatal(1,"failure not latched");
        reset_board();
        initialize();
        reg_read(16'h0502,8'h18); wait(uut.samples==2);
        if(!verified || stopped || uut.raw_status!==8'h18 || uut.retries!==0)
            $fatal(1,"second status");
        if(count<70000) $fatal(1,"pixel clock stopped");
        $display("PASS integrated bridge pads, retry bound, poll loss, reset recovery");
        $finish;
    end
endmodule
"""

def fixture():
    body=WIRE.read_text("utf8")
    cells=PAD.read_text("utf8").split("module tb_probe_pads;")[0]
    return (cells+body[:body.index("    wire [5:0] step;")]+PADS+
            body[body.index("    reg [5:0] idx;"):body.index("    task automatic restart;")]+SCENES).encode()

def inputs(src):
    return [probe.MODEL,src/source.AUX,src/"ms7210_rom_v8.v"]

def token(src):
    return dict(test=sha(read(Path(__file__))),stimulus=sha(fixture()),
                inputs={p.name:sha(read(p)) for p in [*inputs(src),WIRE,PAD,Path(probe.__file__)]})

def simulate(src,verbose=True):
    import io
    from contextlib import redirect_stdout
    model,chip,rom=inputs(src)
    run=token(src)
    env=dict(os.environ,PATH=f"{probe.LIB}/bin;{probe.LIB}/lib;"+os.environ["PATH"])
    msgs=[]
    with TemporaryDirectory(dir=probe.WORK) as base:
        with redirect_stdout(io.StringIO()):
            msgs.append(probe.bench("bus",[chip,rom]))
            msgs.append(probe.bench("pads",[model,chip],["-s","GRS_INST"]))
        f=Path(base)/"tb_display.sv"
        f.write_bytes(fixture())
        subprocess.run([probe.LIB/"bin/iverilog.exe","-g2012","-s","tb_probe_bus","-s","GRS_INST",
                "-o","bridge.vvp",model,chip,rom,f],check=True,env=env,cwd=base,timeout=60)
        result=subprocess.run([probe.LIB/"bin/vvp.exe","bridge.vvp"],text=True,
                env=env,cwd=base,capture_output=True,timeout=120)
        check(result.returncode==0,result.stdout[-700:]+result.stderr[-400:])
        msgs.append(result.stdout)
    lines=[next(x for x in m.splitlines() if x.startswith("PASS ")) for m in msgs]
    check(len(lines)==3 and token(src)==run and not any("FATAL" in m for m in msgs),"bridge evidence")
    if verbose:print(*lines,sep="\n")
    return dict(run,checks=lines)

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("run")
    a=parser.parse_args()
    simulate(source.project(a.run)/"src")
