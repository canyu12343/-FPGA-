"""Digital SCCB and MDIO pin checks on *exact* staged controller sources.

The Realtek peer changes its output 0 or 60 ns after an MDC rising edge.
This supplements the older half-cycle model. No pull-up, board delay, or
threshold measurements are implied. No device operations are performed.
"""
import argparse
from itertools import product
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import stage_osr as one
import stage_osr2 as two
from board19_pins import OUT, check, raw, sha, create, change


ROOT = Path(__file__).resolve().parents[2]
SCCB = ROOT/"verification/v11_verify/tb_sccb_io.sv"
PHY = ROOT/"verification/v10_verify/tb_phy_guard_v10.sv"
SOURCE = {
    SCCB.name:"2a605939b8cdf22d1625668b60d15cb21925949f60236fe9c2425b302cd6a84e",
    PHY.name:"559884cb9c15060e33b2db975fa143be0b1dab443d9a9bb80b7d54cdcee3662e",
    "phy_v8.v":"2da81a2e84a2a82490a5d849dfc97617a1c0c678cbb9f7b98f477623f7937d56",
    "ov5640_dual_init_sync.v":"8dff87cbf80b137540f7ad15438a8b587d830a3344e2dd18f11936b23b205484",
    "i2c_master.v":"f79bfb80f64027131ea8c7a0c4b735ad86a64c8396882ca16cf24ccf5ec63306",
}
SCCB_PS = dict(low=1_300_000,high=600_000,start_hold=600_000,stop_setup=600_000,
               bus_free=1_300_000,restart_setup=600_000,data_setup=100_000)
MDIO_PS = dict(high=32_000,low=32_000,period=80_000,write_setup=10_000,write_hold=10_000,
               valid_min=0,valid_max=60_000)


def staged(name):
    library = two if name.startswith("osr2_") else one
    d = library.run_path(name)
    library.verify(d)
    src = d/"src"
    files = [SCCB,PHY,src/"phy_v8.v",src/"ov5640_dual_init_sync.v",src/"i2c_master.v"]
    check({p.name:sha(raw(p)) for p in files} == SOURCE,"control source changed")
    check(b"2'd2, cur_bus, 1'b0, xfer_rd, 1'b1" in raw(files[3]) and
          b"CLK_FREQ    = 27000000" in raw(src/"contest_board_v9.v"),"unexpected SCCB settings")
    return d


def peer():
    body = change(raw(PHY), b"module tb_phy_guard_v10;",
                  b"module tb_phy_guard_v10 #(parameter integer VALID_NS=0);")
    body = change(body,b" always @(posedge mdc) if (!rst) begin",br'''
 realtime rise=0.0,fall=0.0,change_time=0.0;
 realtime hi=1e12,lo=1e12,per=1e12,setup_t=1e12,hold_t=1e12;
 reg wrote=0;
 always @(mdio) if(!rst)begin
    if(wrote && rise>0)begin
       if($realtime-rise<10.0)$fatal(1,"MDIO hold");
       if($realtime-rise<hold_t)hold_t=$realtime-rise;
    end
    change_time=$realtime;
 end
 always @(negedge mdc) if(!rst)begin
    if($realtime-rise<32.0)$fatal(1,"MDC high");
    if($realtime-rise<hi)hi=$realtime-rise;
    fall=$realtime;
 end
 always @(posedge mdc) if (!rst) begin
    if(fall>0)begin
       if($realtime-fall<32.0 || $realtime-rise<80.0)$fatal(1,"MDC low/period");
       if($realtime-fall<lo)lo=$realtime-fall;
       if($realtime-rise<per)per=$realtime-rise;
    end
    rise=$realtime;
    wrote=dut.write || dut.count<46;
    if(wrote)begin
       if(rise-change_time<10.0)$fatal(1,"MDIO setup");
       if(rise-change_time<setup_t)setup_t=rise-change_time;
    end''')
    return change(body,br'''    n=(n+1)%64;
 end
 always @(negedge mdc)begin
    drive=0;
    if(!rst && n>=47 && answer)begin
       drive=1;value=n==47 ? 1'b0:data[63-n];
    end
 end''',br'''    n=(n+1)%64;
    // Schedule after the previous bit has been sampled, including t=0.
    drive <= #(VALID_NS) n>=47 && answer;
    if(n>=47 && answer)value <= #(VALID_NS) n==47 ? 1'b0:data[63-n];
 end
 final $display("PINS %.3f %.3f %.3f %.3f %.3f",hi,lo,per,setup_t,hold_t);''')


def pin_report(d):
    base = OUT/("board19_management_"+d.name)
    check(base.resolve() == base,"indirect evidence")
    return base


def execute(d, trial=False):
    dst = pin_report(d)
    src = d/"src"
    oss = Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env = dict(os.environ,PATH=os.pathsep.join([str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    sccb, mdc = [], []
    with TemporaryDirectory(dir=OUT) as folder:
        temp = Path(folder)
        top = temp/PHY.name
        create(top,peer())
        def run(tb, module, parameters, production=False, fail=False):
            defs = [f"-P{tb.stem}.{k}={v}" for k,v in parameters.items()]
            exe = temp/"test.vvp"
            opts = dict(cwd=temp,env=env,capture_output=True,text=True,timeout=180,
                        creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
            if production:
                defs.append("-DPRODUCTION")
            cmd = [oss/"bin/iverilog.exe","-g2012","-s",tb.stem,*defs,"-o",exe,src/module,tb]
            result = subprocess.run(cmd,**opts)
            check(not result.returncode and not result.stderr, result.stderr[-500:])
            result = subprocess.run([oss/"bin/vvp.exe",exe], **opts)
            check(not result.stderr and (bool(result.returncode) == fail)
                  and ("PASS " in result.stdout) != fail, result.stdout[-640:]+result.stderr[-320:])
            return result.stdout

        # Inject tVALID > one full period. An engine sampling stale data
        # must never be scored as a valid full-duplex link.
        bad = run(top,"phy_v8.v",dict(VALID_NS=1100),production=True,fail=True)
        check("bad readback" in bad,"unexpected negative result "+bad[-200:])
        for production,delay in product([True] if trial else [True,False],[0,60]):
            text = run(top,"phy_v8.v",dict(VALID_NS=delay),production)
            vals, = [s.split()[1:] for s in text.splitlines() if s.startswith("PINS ")]
            timings = dict(zip(list(MDIO_PS)[:5], (round(float(j)*1000) for j in vals), strict=True))
            check(all(MDIO_PS[k] <= val < 10_000_000 for k,val in timings.items()),"MDIO extremes")
            result = dict(production=production,valid_ns=delay,pin_ps=timings,
                          status=next(s for s in text.splitlines() if s.startswith("PASS ")))
            mdc.append(result)
            print(result,flush=True)
        for combo in product([1,2],[0,300],[0,300],[0,300],[0,300],[100,900]):
            params = dict(zip(("BUS","RISE_NS","FALL_NS","DATA_RISE","DATA_FALL","VALID_NS"),
                              combo,strict=True))
            text = run(SCCB,"i2c_master.v",params)
            readings = [round(1000*float(v)) for v in text.splitlines()[0].split()[5:]]
            times = dict(zip(SCCB_PS,readings,strict=True))
            check(all(SCCB_PS[k]<=t<100_000_000 for k,t in times.items()),"SCCB extremes")
            sccb.append(dict(profile=params,times_ps=times))
            if trial:
                break
    if trial:
        return
    check(len(sccb)==64 and len(mdc)==4,"incomplete timing sweep")
    info = dict(run=d.name, source=SOURCE, peer=sha(peer()),checker=sha(raw(Path(__file__))),
                digital=True, hardware=False, external_pass=None, mdio_limits_ps=MDIO_PS,
                sccb_limits_ps=SCCB_PS, sccb=sccb, mdio=mdc, rejected_mdio_ns=1100,
                minima_ps={k:min(row["times_ps"][k] for row in sccb) for k in SCCB_PS})
    dst.mkdir()
    create(dst/"control.json",json.dumps(info,sort_keys=True,indent=2).encode("ascii"))
    print(info["minima_ps"],sha(raw(dst/"control.json")))


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--trial",action="store_true")
    opt = p.parse_args()
    execute(staged(opt.run),opt.trial)
