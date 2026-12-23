"""Simulate the real panel RAM, HUD, mailbox and PDS clock/data output pads.

One path from 640x480 calibrated luma through physical output primitives.
Stimulus is analytic and generated only in the testbench. No device, network,
capture data, programming tool, or screen state is accessed.
"""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OSS = Path(os.environ.get("PG200_OSS", "D:/cerc01/oss-cad-suite"))
PDS = Path(os.environ.get("PG200_PDS", "D:/PDS_2025.2/PDS_2025.2-ads"))
MODEL = (PDS.parent if PDS.name.lower() == "bin" else PDS) / (
    "arch/vendor/pango/verilog/simulation/GTP_ODDR_E1.v")


def simulate(run):
    if not re.fullmatch(r"(?:screen|swift)_\d{8}_\d{6}_\d{6}_s[123]", run):
        raise ValueError("Select a staged display build.")
    build = ROOT/".sim_out/pds_v10"/run
    if build.resolve(strict=True) != build:
        raise ValueError("Unexpected build path.")
    rtl = [build/"src"/(n+".v") for n in (
        "ms7210_v8", "view_badge_v11", "view_cell_v11", "contest_view_v11")]
    sources = [MODEL, *rtl, HERE/"hdmi_panel_scan.sv"]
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
        subprocess.run([OSS/"bin/iverilog.exe", "-g2012", "-s", "GRS_INST",
                        "-s", "hdmi_panel_scan", "-o", "scan.vvp", *sources],
                       cwd=td, env=env, check=True, timeout=90)
        p = subprocess.run([OSS/"bin/vvp.exe", "scan.vvp"], text=True,
                           cwd=td, env=env, capture_output=True, timeout=2100)
    m = re.search(r"^PASS panel pin raster 1237500 ticks 614400 central samples HUD (\d+)$",
                  p.stdout, re.M)
    if p.returncode or not m or "FATAL" in p.stdout+p.stderr or snapshot() != before:
        raise RuntimeError(p.stdout[-700:] + p.stderr[-400:] or "panel scan failed")
    return dict(build=run, inputs=before, raster_pixels=1237500, active_pixels=921600,
                compared_rgb=614400, hud_pixels=int(m[1]), sink_confirmed=False,
                simulation_only=True, summary=m[0])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run")
    print(json.dumps(simulate(cli.parse_args().run), sort_keys=True))
