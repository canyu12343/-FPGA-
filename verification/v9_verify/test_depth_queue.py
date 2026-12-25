"""Offline dual-clock block ownership and wire-protocol regression."""
import hashlib,subprocess,os,sys,shutil,json
from datetime import datetime
from pathlib import Path
from check_depth_wire import check

ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/"hardware/pds_board_vga64/depth_v9"
BENCH=ROOT/"verification/v9_verify"
TOOLS=Path("D:/cerc01/oss-cad-suite")


def run(top,files,aux=(),defines=(),init=None):
    out=ROOT/".sim_out/v9"/(top+"_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    print(out,flush=True)
    src=out/"src"
    src.mkdir(parents=True)
    if init:init(out)
    env=dict(os.environ)
    env["PATH"]=str(TOOLS/"bin")+";"+str(TOOLS/"lib")+";"+env["PATH"]
    inputs=[*files,*aux]
    def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
    for p in inputs:shutil.copyfile(p,src/p.name)
    seal={str(p.relative_to(ROOT)):digest(p) for p in inputs}
    (out/"hashes.json").write_text(json.dumps(seal,indent=2))
    for stage,cmd in (("compile",["iverilog","-g2012","-s",top,"-o","run.vvp",*defines,*[str(src/p.name) for p in files]]),
                      ("run",["vvp","run.vvp"])):
        cmd[0]=str(TOOLS/"bin"/(cmd[0]+".exe"))
        with (out/(stage+".log")).open("x") as stream:
            proc=subprocess.run(cmd,stdout=stream,stderr=subprocess.STDOUT,cwd=out,env=env,timeout=350)
        result=(out/(stage+".log")).read_text(encoding="utf8",errors="replace")
        if result:print(result[-600:])
        if proc.returncode or (stage=="run" and "PASS" not in result):raise RuntimeError(stage)
    assert all(digest(ROOT/p)==h for p,h in seal.items())
    return out


if __name__=="__main__":
    top="tb_depth_queue_v9"
    files=[BASE/("depth_"+f+"_v9.v") for f in ("mac","crc","queue")]+[BENCH/(top+".sv")]
    aux=[ROOT/"software/host_pc/udp_depth_v9.py",BENCH/"check_depth_wire.py",Path(__file__)]
    folder=run(top,files,aux)
    check(folder/"blocks.bin")
    (folder/"status.txt").write_text("PASS\n")
