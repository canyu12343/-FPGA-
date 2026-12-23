"""Independent raster check on the same four Verilog files used by PDS."""
import argparse
import hashlib
import json
import os
import subprocess
import tempfile
from pathlib import Path
from panel_compile import HERE, ROOT, BADGE, PREVIEW, PANEL
from panel_preview import make_scene, overlay

DUT=(BADGE,PREVIEW,PANEL,"view_cell_v11.v")
TEST=HERE/"tb_panel_v16.sv"
OUT=ROOT/".sim_out/v11/display_ui"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def signature(src):
    return dict(inputs={k:sha(src/k) for k in DUT},
                check={k.name:sha(k) for k in (TEST,HERE/"panel_art.py",HERE/"panel_preview.py",Path(__file__))})


def vector(box,xyz,flags):
    word=flags
    for v in box:word=(word<<16)|int(v)
    for v in xyz:word=(word<<32)|(int(v)&0xffffffff)
    return f"{word:044x}\n"


def exercise(src):
    packed,box,point=make_scene()
    expected=overlay(packed,box,point)
    pkg=Path(os.environ.get("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env=dict(os.environ,PATH=f"{pkg}/bin;{pkg}/lib;"+os.environ["PATH"])
    before=signature(src)
    OUT.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUT) as item:
        d=Path(item)
        with (d/"cells.hex").open("w",encoding="ascii",newline="\n") as f:
            f.writelines(f"{n:03x}\n" for n in packed.flat)
        with (d/"raster.hex").open("w",encoding="ascii",newline="\n") as f:
            f.writelines(f"{n:06x}\n" for n in expected.flat)
        with (d/"vector.hex").open("w",encoding="ascii",newline="\n") as f:
            f.write(vector(box,point,0xd064))
            f.write(vector(box,[-10000,0,1],0xdc00))
            f.write(vector(box,[-9999,0,9999],0xd000))
        subprocess.run([pkg/"bin/iverilog.exe","-g2012","-s","tb_panel_v16",
                  "-o","bench",*(src/k for k in DUT),TEST],cwd=d,env=env,check=True,timeout=120)
        print("Running registered scan",flush=True)
        p=subprocess.run([pkg/"bin/vvp.exe","-i","bench"],cwd=d,env=env,
                        stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=1800)
        log=p.stdout.decode("ascii",errors="replace").replace("\r","")
        print(log,flush=True)
        if (p.returncode or log.count("PASS ")!=5 or "PASS 1237500 cycles 921600 RGB" not in log
                or "ERROR" in log or "WARNING" in log or signature(src)!=before):
            raise RuntimeError("invalid raster")
        return dict(before,cycles=1237500,pixels=921600,reference=sha(d/"raster.hex"),
                    test_input=sha(d/"cells.hex"),certificate=sha(d/"vector.hex"),synthetic=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("src",nargs="?",type=Path,default=OUT/"rtl")
    result=exercise(parser.parse_args().src.resolve())
    print(json.dumps(result,sort_keys=True))
