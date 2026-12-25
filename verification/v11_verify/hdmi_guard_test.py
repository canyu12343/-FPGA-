"""Offline guard tests. No board, live serial port, UDP port or camera access."""
from hashlib import sha256
import argparse
import json
import os
import re
import struct
import subprocess
import tempfile
from pathlib import Path

import hdmi_guard_port as port
from hdmi_panel_scan import OSS, MODEL, HERE, ROOT

I2C=r"""
    wire [5:0] step;
    wire [2:0] fault;
    wire [7:0] echo_value,status;
    wire [15:0] samples;
    wire good,failed,busy;
    wire [1:0] attempts;
    reg restart=0;
    hdmi_guard_i2c #(.WARMUP(3),.COOLDOWN(9)) dut(
        clk,rst,!rst,restart,scl,sda,good,failed,busy,
        step,fault,echo_value,status,samples,attempts);
    defparam dut.setup.Q=5,dut.setup.STRETCH=22,dut.setup.RESET_LENGTH=24,
             dut.setup.SETTLE=160,dut.setup.POLL=125;
    assign ready=dut.ignored_reset;
"""

SCENE=r"""
    task automatic initialize;
        integer j;
        begin
            reg_write(3,8'h5a); reg_read(3,8'h5a);
            for(j=0;j<49;j=j+1)begin
                idx=j; #1;
                reg_write(cmd[23:8],cmd[7:0]);
            end
            if(good!==0)$fatal(1,"too early");
            reg_read(16'h0502,8'hc3);
            wait(good==1);
            if(status!==8'hc3 || samples!==1 || attempts!==0 || fault!==0 || failed!==0 || step!==51)
                $fatal(1,"missing configuration or incorrect poll");
        end
    endtask
    task automatic fire;
        begin
            @(negedge clk);restart=1;
            @(negedge clk);restart=0;
        end
    endtask
    integer k;
    initial begin #6000000; $fatal(1,"I2C timeout");end
    initial begin
        repeat(7)@(negedge clk);rst=0;
        initialize();
        fork
            reg_read(16'h0502,8'h33);
            begin @(negedge scl); repeat(12)@(negedge clk);fire();end
        join
        for(k=0;k<4;k=k+1)begin
            begin_msg();expect_byte(8'hb2,0);end_msg();
        end
        wait(failed==1);
        repeat(80)@(posedge clk);
        if(sda!==1 || scl!==1 || good!==0 || busy!==0 || attempts!==3)
            $fatal(1,"unbounded retry");
        fire();
        initialize();
        $display("PASS B2 warm start, poll STOP, three retries, fault retention and manual recovery");
        $finish;
    end
endmodule
"""

def stimulus(template,bus):
    nonce=0xb165
    op=port.mode(1,444,True)
    good=port.encode(op,nonce)
    ack=struct.pack("<2sBH",b"\xa5\x5f",op,nonce)+bytes(17)
    def mutate(*positions):
        b=bytearray(good[:-2])
        for k in positions:b[k]^=0x04
        return bytes(b)+port.crc(b)
    for key,frame in dict(VALID=good,BADCRC=good[:-1]+bytes((good[-1]^1,)),
            BADSIG=mutate(4),BADINV=mutate(9),BADOP=mutate(8,9),ACK=ack+port.crc(ack)).items():
        template=template.replace("@"+key+"@",frame[::-1].hex())
    wire=bus[:bus.index("    wire [5:0] step;")]+I2C+bus[
        bus.index("    reg [5:0] idx;"):bus.index("    task automatic restart;")]+SCENE
    return (template+"\n"+wire).encode()


def simulate(src,scan=False):
    root=ROOT/".sim_out/pds_v10"
    if (src.parent.parent!=root or src.resolve(strict=True)!=src or src.name!="src" or
            not re.fullmatch(r"guard(?:30|42)_\d{8}_\d{6}_\d{6}_s[123]",src.parent.name)):
        raise ValueError("Expected a staged guard source directory")
    manifest=src.parent/"assembly.json"
    table=json.loads(manifest.read_bytes())["files"]
    inputs=[MODEL,*[src/(n+".v") for n in
            ("ms7210_v8","ms7210_rom_v8","latency_uart_v9","uart_tx_8n2")]]
    template=HERE/"hdmi_guard_tb.sv"
    responder=ROOT/"hardware/pds_board_vga64/hdmi_probe_v11/tb_probe_bus.sv"
    def snapshot():
        h={}
        for item in [*inputs,template,responder,Path(__file__),Path(port.__file__),manifest]:
            if item.resolve(strict=True)!=item:raise ValueError("Link not allowed")
            val=sha256(item.read_bytes()).hexdigest()
            if item.parent==src and val!=table[item.name]:raise ValueError("Changed input")
            h[item.name]=val
        return h
    before=snapshot()
    bench=stimulus(template.read_text(),responder.read_text())
    env=dict(os.environ,PATH=os.pathsep.join([str(OSS/"bin"),str(OSS/"lib"),os.environ["PATH"]]))
    names=["hdmi_guard_pad_test","hdmi_guard_wire_test","tb_probe_bus","hdmi_guard_uart_test"]
    if scan:names.append("hdmi_guard_scan_test")
    checks=[]
    with tempfile.TemporaryDirectory(dir=ROOT/".sim_out/v11") as work:
        (Path(work)/"test.sv").write_bytes(bench)
        for n in names:
            cmd=[OSS/"bin/iverilog.exe","-g2012","-s","GRS_INST","-s",n,
                 "-o","run.vvp",*inputs,"test.sv"]
            result=subprocess.run(cmd,cwd=work,env=env,capture_output=True,text=True,timeout=90)
            if result.returncode or re.search(r"error|expects|unknown|pruning|padding",result.stderr,re.I):
                raise RuntimeError(n+": "+result.stderr[-900:])
            run=subprocess.run([OSS/"bin/vvp.exe","run.vvp"],cwd=work,env=env,capture_output=True,
                                text=True,timeout=1500 if scan else 180)
            matches=re.findall(r"^PASS .+$",run.stdout,re.M)
            if len(matches)!=1 or "FATAL" in run.stdout+run.stderr or run.returncode:
                raise RuntimeError(n+": "+run.stdout[-500:]+run.stderr[-400:])
            checks.append(matches[0])
    if snapshot()!=before:raise ValueError("Changed while simulating")
    return dict(inputs=before,checks=checks,stimulus=sha256(bench).hexdigest(),physical=False)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--full-scan",action="store_true")
    a=p.parse_args()
    result=simulate(ROOT/".sim_out/pds_v10"/a.run/"src",a.full_scan)
    for line in result["checks"]:print(line)
    print("Stimulus",result["stimulus"])
