"""Run both launch phases simultaneously from one committed synthetic frame.

The timing/data checks sample actual PDS DDR output models.  The duplicated
pad bank exists in the test only. No physical HDMI sink is involved.
"""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

from hdmi_panel_scan import HERE,ROOT,OSS,MODEL

SIM="""
    wire phase_a, phase_b, snap_a, snap_b, applied_a, applied_b, vendor_clock;
    wire [5:0] flags_a,flags_b;
    wire [26:0] primary,alternate,vendor;
    hdmi_guard_pixels va(pix,prst,3'b000,internal,primary,phase_a,snap_a,flags_a);
    hdmi_guard_pixels vb(pix,prst,3'b101,internal,alternate,phase_b,snap_b,flags_b);
    hdmi_guard_pads a(pix,prst,phase_a,primary,pin_clock,pins,applied_a);
    hdmi_guard_pads b(pix,prst,phase_b,alternate,vendor_clock,vendor,applied_b);
    reg [26:0] vendor_last;
    reg seen_masked;
    always @(negedge pix)begin
        #1300;
        if(live)begin
            if(vendor_clock!==1 || applied_a!==0 || applied_b!==1 ||
               vendor!=={pins[26:3]&24'hf0f0f0,pins[2:0]})
                $fatal(1,"vendor phase data or mask mismatch");
            vendor_last=vendor;
            seen_masked=1;
        end
    end
    always @(posedge pix)begin
        #1300;
        if(live && seen_masked===1 && (vendor_clock!==0 || vendor!==vendor_last))
           $fatal(1,"vendor phase did not hold to sampling edge");
    end
"""

def fixture(source):
    old="    probe_pads pads(pix,internal,pin_clock,pins);"
    done="        $finish;"
    if source.count(old)!=1 or source.count(done)!=1:raise ValueError("changed bench")
    return source.replace(old,SIM).replace(done,"""        #2600;
        if(flags_a!==6'b000110 || flags_b!==6'b101110 || overlay!=35392)
           $fatal(1,"scan health or HUD mismatch %b %b",flags_a,flags_b);
        $display("PASS phase 0 RGB888, phase 1 masked RGB444, two stable 27-bit buses");
        $finish;""")


def simulate(run):
    if not re.fullmatch(r"guard(?:42|30)_\d{8}_\d{6}_\d{6}_s[123]", run):
        raise ValueError("Select a staged display build.")
    build = ROOT/".sim_out/pds_v10"/run
    if build.resolve(strict=True) != build:
        raise ValueError("Unexpected build path.")
    rtl = [build/"src"/(n+".v") for n in (
        "ms7210_v8", "view_badge_v11", "view_cell_v11", "contest_view_v11")]
    sources = [MODEL, *rtl, HERE/"hdmi_panel_scan.sv", Path(__file__)]
    manifest = json.loads((build/"assembly.json").read_bytes())["files"]

    def snapshot():
        result = {}
        for p in sources:
            if p.resolve(strict=True) != p:
                raise ValueError("Unexpected source path.")
            digest = sha256(p.read_bytes()).hexdigest()
            if p in rtl and digest != manifest[p.name]:
                raise ValueError("Staging changed for " + p.name)
            result[p.name] = digest
        return result

    before = snapshot()
    env = dict(os.environ, PATH=os.pathsep.join(
        [str(OSS/"bin"), str(OSS/"lib"), os.environ["PATH"]]))
    with tempfile.TemporaryDirectory(dir=ROOT/".sim_out/v11") as td:
        (Path(td)/"scan.sv").write_bytes(fixture(sources[-2].read_text()).encode())
        subprocess.run([OSS/"bin/iverilog.exe", "-g2012", "-s", "GRS_INST",
                        "-s", "hdmi_panel_scan", "-o", "scan.vvp", MODEL,*rtl,"scan.sv"],
                       cwd=td, env=env, check=True, timeout=90)
        p = subprocess.run([OSS/"bin/vvp.exe", "scan.vvp"], text=True,
                           cwd=td, env=env, capture_output=True, timeout=2100)
    m = re.search(r"^PASS panel pin raster 1237500 ticks 614400 central samples HUD (\d+)$",
                  p.stdout, re.M)
    if p.returncode or not m or "PASS phase 0" not in p.stdout or "FATAL" in p.stdout+p.stderr or snapshot() != before:
        raise RuntimeError(p.stdout[-700:] + p.stderr[-400:] or "panel scan failed")
    return dict(build=run, inputs=before, raster_pixels=1237500, active_pixels=921600,
                compared_rgb_per_phase=614400,phases=[0,1], hud_pixels=int(m[1]), sink_confirmed=False,
                simulation_only=True, summary=m[0])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run")
    print(json.dumps(simulate(cli.parse_args().run), sort_keys=True))
